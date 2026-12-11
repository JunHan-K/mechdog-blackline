"""Side-camera inspection missions on the Raspberry Pi, feedback on the MechDog (sound + head LED, Wi-Fi).

    python3 mission_pi.py                       # starts with mission "sort", web page on :8080
    python3 mission_pi.py --mission hazard      # sort | hazard | vest | off
    python3 mission_pi.py --source http://192.168.0.16:81/stream --bottom http://192.168.0.15:81/stream

Open http://woojin.local:8080/ (or http://<pi-ip>:8080/) on the laptop:
  bottom camera line view + robot state, side camera annotated view, mission buttons, "save background", and (sort) drag the LEFT / RIGHT boards.

Uses the detectors of sort_check.py / hazard_check.py / vest_check.py unchanged (evaluate + draw).
Default (auto): feedback only while the robot waits on a black square ("미션 지점"); the robot
walks on after K and stays after X. --continuous: feedback whenever the stable verdict changes:
  good  (sort OK, hazard SECURED, vest PASS)    -> K  green + beep-beep
  bad   (sort FAIL, hazard HAZARD, vest FAIL)   -> X  red + low beep
  idle  (empty scene / camera lost / mission off) -> I  blue + tick
The robot's black-line following (bottom camera, robot firmware) is not affected.
The camera serves ONE stream client: while this runs, view the side camera here, not on cam_view2.html.
"""
import argparse
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'tools'))
import hazard_check  # noqa: E402
import sort_check    # noqa: E402
import vest_check    # noqa: E402
from linevision import LineDetector  # noqa: E402
from vest_check import Stabilizer  # noqa: E402

W, H = 320, 240
STALE_S = 1.5            # older frame: no new verdict (shown with a DELAY tag)
LOST_S = 5.0             # older frame: camera really lost -> NO CAMERA screen, idle feedback
SQ_STOP_FRAMES = 3        # lane mode: black square in this many bottom frames in a row -> station
SQ_CLEAR_FRAMES = 10      # ... and gone this many frames in a row -> square passed
MISSION_TIMEOUT_S = 20    # no verdict at the station this long -> X
MISSION_RESUME_S = 2      # after K wait this long, then walk on
K_RESEND_S = 1.5          # robot still "미션 지점" this long after K -> send K again
VIEW_FPS = 10            # frames per second sent to each browser (keeps the Pi's Wi-Fi free for the cameras)
FEEDBACK = {'G': 'K', 'E': 'X', 'O': 'I', 'B': 'I'}   # PC lamp codes -> robot Wi-Fi feedback


class RobotAddr:
    """mechdog.local -> (ip, 9100), cached; looked up again at most every 10 s after a failure"""

    def __init__(self, host):
        self.host, self.addr, self.t_fail = host, None, 0.0
        self.lock = threading.Lock()

    def get(self):
        with self.lock:
            if self.addr is None and time.monotonic() - self.t_fail > 10:
                try:
                    self.addr = (socket.gethostbyname(self.host), 9100)
                except OSError:
                    self.t_fail = time.monotonic()
            return self.addr

    def forget(self):
        with self.lock:
            self.addr, self.t_fail = None, 0.0


ROBOT_ADDR = None


class Robot:
    """UDP feedback to the robot main.py (port 9100). Fire-and-forget; reply only logged."""

    def __init__(self, host, log):
        self.host, self.log = host, log
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.15)
        self.before_go = None

    def send(self, code):
        try:
            addr = ROBOT_ADDR.get()
            if addr is None:
                self.log('robot send %s: robot address unknown' % code)
                return False
            if code == 'G' and self.before_go:
                self.before_go(addr)               # lane mode: fresh A first, else the robot starts line-following
            self.sock.sendto(code.encode(), addr)
            try:
                reply = self.sock.recvfrom(64)[0].decode('utf-8', 'replace')
            except socket.timeout:
                reply = 'no reply'
            self.log('robot <- %s (%s)' % (code, reply))
            return reply.startswith('FB')
        except OSError as e:
            self.log('robot send failed: %s' % e)
            return False


SQ_BAR_Y = 46             # lane mode: station = black bar across the lane at/below this row (0..119 of 160x120); set from /state bar_y
SQ_BAR_SHARE = 0.6        # a row is 'bar' when this share of the columns between the lines is dark
SQ_DARK_T = 70            # gray below this = black tape
SQ_FRAC = 0.55            # black share of the lower 2/3 of the bottom image -> black square
SQ_COLS = 0.75            # ... and black must reach across this share of the columns


LANE_V = 60               # HSV brightness below this = black tape (wood floor is far brighter)
LANE_GAIN = 150           # (right score - left score) * gain -> steering angle (300 swung -30/+30)
LANE_SMOOTH = 0.6         # new steering = old + SMOOTH * (computed - old)
LANE_DEAD = 0.01          # score difference below this = straight
LANE_MAX = 30             # steering angle limit sent to the robot
LANE_HOLD_S = 1.5         # keep sending the last steering this long when the bottom picture stalls
LANE_BIAS = 0             # added to every steering command (- = right). 2026-12-06: robot #2 drifts left in lane mode
LANE_SIGN = 1             # image right = robot's left on this camera (mirrored) -> line on image right -> turn right (-)


LANE_CGAIN = 60           # lane-centre offset (-1..1 of half width) * gain -> steering angle
LANE_KI = 10              # steady drift: integral of the centre offset (deg per offset*s), capped at LANE_IMAX
LANE_IMAX = 12
LANE_CDEAD = 0.06         # centre offset below this = straight (no steering)
LANE_CMAX = 28            # steering limit for lane centring (gentle; 30 swung the robot)
LANE_V_FRAC = 0.65        # dark = brightness below this share of the median floor brightness ...
LANE_V_MAX = 150          # ... but never brighter than this
LANE_ROW0, LANE_ROW1 = 0, 66   # rows (of 120) searched for the two lines
LANE_MIN_DARK = 0.02      # share of a half-image column band that must be dark to count as a line


def lane_steer(frame):
    """keep the robot in the middle between the two black lane lines.
    -> (angle, left line x, right line x (0..159 or None), dark mask 160x120)"""
    small = cv2.resize(frame, (160, 120), interpolation=cv2.INTER_AREA)
    v = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)[:, :, 2]
    thr = min(LANE_V_MAX, LANE_V_FRAC * float(np.median(v)))   # follows the floor brightness
    dark = (v < thr).astype(np.float32)
    band = dark[LANE_ROW0:LANE_ROW1, :].copy()   # upper half: with the robot inside the lane both lines show up there
    band[band.mean(axis=1) > 0.5] = 0         # rows dark across the image = the station bar, not lane lines
    col = band.mean(axis=0)                   # dark share per column
    # dark column runs = line candidates (no fixed left/right halves: a yawed robot sees one line cross the middle)
    on = col >= LANE_MIN_DARK * 5
    runs, start = [], None
    for x in range(161):
        if x < 160 and on[x]:
            start = x if start is None else start
        elif start is not None:
            if x - start >= 2:
                c = col[start:x]
                runs.append(float((c * np.arange(start, x)).sum() / c.sum()))
            start = None
    st = lane_steer.__dict__
    pl, pr, width = st.get('xl'), st.get('xr'), st.get('width', 140.0)
    xl = xr = None
    if len(runs) >= 2 and runs[-1] - runs[0] < 0.5 * width:   # two blobs too close = one line (tape edge / curve)
        runs = [runs[0]] if pl is not None and abs(runs[0] - pl) < abs(runs[-1] - (pr if pr is not None else 999))             else [runs[-1]]
    if len(runs) >= 2:
        xl, xr = runs[0], runs[-1]
    elif len(runs) == 1:
        x = runs[0]
        recent = time.monotonic() - st.get('seen', 0.0) < 0.5
        if x < 25 or x > 135:                     # at the image edge: that side's line
            is_left = x < 80
        elif recent and pl is not None and pr is not None:   # the one we still see = the one it is closest to
            is_left = abs(x - pl) <= abs(x - pr)
        else:
            is_left = x < 80
        xl, xr = (x, None) if is_left else (None, x)
    if xl is not None and xr is not None and xr - xl > 40:
        st['width'] = 0.8 * width + 0.2 * (xr - xl)   # lane width at this camera angle (for one-line moments)
        centre = (xl + xr) / 2
    elif xl is not None:
        centre = xl + st.get('width', 140.0) / 2
    elif xr is not None:
        centre = xr - st.get('width', 140.0) / 2
    else:
        centre = None
    if xl is not None or xr is not None:
        st['xl'], st['xr'], st['seen'] = xl if xl is not None else pl, xr if xr is not None else pr, time.monotonic()
    if centre is None:                        # no line at all
        return None, None, None, dark
    err = (centre - 80.0) / 80.0              # + = lane centre on the image right
    gain = LANE_CGAIN if (xl is not None and xr is not None) else LANE_CGAIN * 0.8   # one line = a bit less sure
    now = time.monotonic()
    dt = min(0.3, now - st.get('t', now))
    st['t'] = now
    if st.get('walking'):                      # integrate only while walking (no wind-up at a standstill)
        st['i'] = max(-LANE_IMAX, min(LANE_IMAX, st.get('i', 0.0) - LANE_SIGN * LANE_KI * err * dt))
    angle = (0 if abs(err) < LANE_CDEAD else -LANE_SIGN * gain * err) + st.get('i', 0.0)
    angle = int(round(angle))
    return max(-LANE_CMAX, min(LANE_CMAX, angle + LANE_BIAS)), xl, xr, dark


def bar_row(dmask, xl, xr):
    """black bar across the lane (station square seen from the forward-tilted camera) -> its centre row 0..119 or None"""
    a, b = (int(xl) + 8, int(xr) - 8) if (xl is not None and xr is not None and xr - xl > 40) else (40, 120)
    rows = np.nonzero(dmask[:, a:b].mean(axis=1) > SQ_BAR_SHARE)[0]
    if len(rows) < 2:
        return None
    near = [rows[-1]]                         # nearest (lowest) bar = the square's near edge
    for r in rows[-2::-1]:
        if near[-1] - r > 2:
            break
        near.append(r)
    return float(np.mean(near)) if len(near) >= 2 else None


def square_score(frame):
    """-> (black share, column share) of the lower 2/3 of the bottom image"""
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    g = g[g.shape[0] // 3:, :]
    dark = g < SQ_DARK_T
    return float(dark.mean()), float((dark.mean(axis=0) > 0.5).mean())


class BottomView:
    """Bottom camera -> black-line overlay (same detector the camera firmware runs) + robot state.
    Display only: the robot follows the line by itself (camera I2C), nothing is sent from here."""

    def __init__(self, url, robot_host, publish):
        self.url, self.robot_host, self.publish = url, robot_host, publish
        self.cam = sort_check.MjpegCamera(url)
        self.det = LineDetector()
        self.robot_state, self.robot_raw, self.running = '...', '', True
        self.info = {'found': None, 'error': None, 'camera_ok': False, 'robot': '...', 'dark': None,
                     'square': False}
        self.sq_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.missions_on = lambda: True
        self.lane_on = lambda: False
        self.hold = False                     # True = stop sending lane steering (robot stops at a station)
        self.sq_n = self.nsq_n = 0            # consecutive frames with / without the black square
        self.angle, self.angle_t = 0, 0.0     # latest lane steering and when it was computed
        threading.Thread(target=self._steer_tx, daemon=True).start()
        threading.Thread(target=self._status, daemon=True).start()
        threading.Thread(target=self._run, daemon=True).start()

    def _steer_tx(self):
        """send the latest lane steering every 0.1 s, so a short camera/Wi-Fi gap does not stop the robot;
        a picture older than LANE_HOLD_S -> nothing is sent -> the robot stops by itself after 1 s"""
        while self.running:
            if self.lane_on() and not self.hold and time.monotonic() - self.angle_t < LANE_HOLD_S:
                addr = ROBOT_ADDR.get()
                if addr:
                    try:
                        self.sq_sock.sendto(b'A%d' % self.angle, addr)
                    except OSError:
                        pass
            time.sleep(0.1)

    def _status(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        while self.running:
            try:
                addr = ROBOT_ADDR.get()
                if addr is None:
                    raise OSError('no address')
                s.sendto(b'P', addr)
                msg = s.recvfrom(256)[0].decode('utf-8', 'replace')
                while not msg.startswith('STATE'):          # skip feedback replies
                    msg = s.recvfrom(256)[0].decode('utf-8', 'replace')
                txt, _, dist = msg[6:].partition('|')
                self.robot_raw = txt
                self.robot_state = '%s  (초음파 %s cm)' % (txt, dist or '?')
            except OSError:
                self.fails = getattr(self, 'fails', 0) + 1
                if self.fails >= 3:                  # one lost UDP packet is not "robot gone"
                    self.robot_state, self.robot_raw = '로봇 응답 없음', ''
                if self.fails % 10 == 0:
                    ROBOT_ADDR.forget()              # robot IP may have changed
                time.sleep(0.5)
                continue
            self.fails = 0
            time.sleep(0.5)

    def _run(self):
        blank = np.zeros((240, 320, 3), np.uint8)
        last_stamp, last_img = None, None
        while self.running:
            frame, age = self.cam.latest()
            ok = frame is not None and age <= STALE_S
            if ok and self.cam.stamp == last_stamp:
                time.sleep(0.01)
                continue
            if ok:
                last_stamp = self.cam.stamp
                res = self.det.detect(frame)
                img = cv2.resize(res['overlay'], (320, 240), interpolation=cv2.INTER_NEAREST)
                if res['found']:
                    e = res['error']
                    side = 'CENTER' if abs(e) < 0.07 else ('RIGHT' if e > 0 else 'LEFT')
                    txt, col = 'LINE %s err %+.2f' % (side, e), (0, 255, 0)
                    cx = int(160 + e * 160)
                    cv2.line(img, (160, 235), (cx, 150), (0, 255, 255), 2)
                else:
                    txt, col = 'NO LINE', (0, 0, 255)
                cv2.putText(img, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
                cv2.putText(img, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
                lane_steer.__dict__['walking'] = self.robot_raw.startswith('차선 주행')
                angle, xl, xr, dmask = lane_steer(frame)
                if angle is None:                    # no line at all: keep the last steering for LANE_HOLD_S, then stop
                    angle = self.angle
                    lost_line = True
                else:
                    lost_line = False
                tint = cv2.resize(dmask, (320, 240), interpolation=cv2.INTER_NEAREST) > 0
                img[tint] = (0.5 * img[tint] + (0, 0, 127)).astype(np.uint8)
                lane = self.lane_on() and not self.hold
                if not lost_line:
                    angle = int(round(self.angle + LANE_SMOOTH * (angle - self.angle)))   # smooth out frame noise
                    self.angle, self.angle_t = angle, time.monotonic()   # sent by _steer_tx every 0.1 s
                ax = int(160 - LANE_SIGN * angle * 3)    # arrow toward where the robot is steered (image side)
                cv2.arrowedLine(img, (160, 230), (ax, 170), (255, 255, 0) if lane else (128, 128, 128), 3)
                y0, y1 = LANE_ROW0 * 2, LANE_ROW1 * 2
                cv2.rectangle(img, (0, y0), (319, y1), (255, 0, 255), 1)                       # search band
                for x in (xl, xr):
                    if x is not None:
                        cv2.line(img, (int(x * 2), y0), (int(x * 2), y1), (0, 255, 0), 2)
                if xl is not None and xr is not None:
                    cv2.line(img, (int(xl + xr), y0), (int(xl + xr), y1), (0, 255, 255), 2)   # lane centre
                cv2.line(img, (160, 200), (160, 239), (255, 255, 255), 1)                      # robot centre
                cv2.putText(img, 'LANE %s A=%+d%s' % ('ON' if lane else 'off', angle, '  NO LINE' if lost_line else ''), (6, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
                self.info.update(lane=lane, steer=angle,
                                 lane_lr=[None if xl is None else round(xl), None if xr is None else round(xr)])
                frac, cols = square_score(frame)
                by = bar_row(dmask, xl, xr)
                if by is not None:
                    cv2.line(img, (0, int(by * 2)), (319, int(by * 2)), (255, 255, 255), 1)
                if SQ_BAR_Y is not None:
                    cv2.line(img, (0, int(SQ_BAR_Y * 2)), (319, int(SQ_BAR_Y * 2)), (0, 128, 255), 1)   # stop row
                if self.lane_on():
                    square = by is not None and SQ_BAR_Y is not None and by >= SQ_BAR_Y
                else:
                    square = frac >= SQ_FRAC and cols >= SQ_COLS
                self.info['bar_y'] = None if by is None else round(by, 1)
                self.sq_n, self.nsq_n = (self.sq_n + 1, 0) if square else (0, self.nsq_n + 1)
                if square and self.missions_on() and not self.lane_on():  # line mode: robot stops itself on Q
                    try:
                        addr = ROBOT_ADDR.get()
                        if addr:
                            self.sq_sock.sendto(b'Q', addr)
                    except OSError:
                        pass
                    cv2.putText(img, 'BLACK SQUARE', (6, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                    cv2.putText(img, 'BLACK SQUARE', (6, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                cv2.putText(img, 'black %.0f%% cols %.0f%%' % (frac * 100, cols * 100), (6, 232),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
                self.info.update(found=res['found'], error=res['error'], dark=[round(frac, 2), round(cols, 2)],
                                 square=square)
                last_img = img
            elif frame is not None and age <= LOST_S and last_img is not None:
                img = last_img.copy()
                cv2.putText(img, 'DELAY %.1fs' % age, (220, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 2)
                time.sleep(0.2)
            else:
                img = blank.copy()
                cv2.putText(img, 'NO CAMERA ' + self.url.split('/')[2], (6, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                self.info.update(found=None, error=None)
                time.sleep(0.2)
            self.info.update(camera_ok=ok, robot=self.robot_state,
                             age_ms=int(age * 1000) if frame is not None else None)
            self.publish(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes())

    def close(self):
        self.running = False
        self.cam.close()


class Missions:
    def __init__(self):
        self.sort_cfg = json.load(open(sort_check.CFG_PATH)) if os.path.exists(sort_check.CFG_PATH) else {'slots': {}}
        self.sort_bg = cv2.imread(sort_check.BG_PATH) if os.path.exists(sort_check.BG_PATH) else None
        self.hazard_bg = cv2.imread(hazard_check.BG_PATH) if os.path.exists(hazard_check.BG_PATH) else None
        self.vest_cfg = vest_check.load_config()

    def stable_s(self, name):
        return {'sort': sort_check.STABLE_S, 'hazard': hazard_check.STABLE_S,
                'vest': self.vest_cfg['stable_s']}.get(name, 1.0)

    def run(self, name, frame, stable_value):
        """-> (verdict, lamp code for that verdict dict, annotated image)"""
        self.why = ''
        if name == 'sort':
            bg = self.sort_bg if self.sort_bg is not None and self.sort_bg.shape == frame.shape else None
            res = sort_check.evaluate(frame, self.sort_cfg, bg)
            self.why = str(res.get('why') or '')
            return res['verdict'], sort_check.LAMP, sort_check.draw(frame, res, self.sort_cfg, stable_value)
        if name == 'hazard':
            bg = self.hazard_bg if self.hazard_bg is not None and self.hazard_bg.shape == frame.shape else None
            res = hazard_check.evaluate(frame, bg)
            self.why = str(res.get('why') or '')
            return res['verdict'], hazard_check.LAMP, hazard_check.draw(frame, res, stable_value)
        if name == 'vest':
            res = vest_check.evaluate(frame, self.vest_cfg, False)
            self.why = str(res.get('why') or '')
            return res['verdict'], vest_check.LAMP, vest_check.draw(frame, res, stable_value, 'A', None)
        return None, {}, frame.copy()

    def save_background(self, name, frame):
        if name == 'sort':
            self.sort_bg = frame.copy()
            cv2.imwrite(sort_check.BG_PATH, frame)
        elif name == 'hazard':
            self.hazard_bg = frame.copy()
            cv2.imwrite(hazard_check.BG_PATH, frame)
        else:
            return False
        return True

    def set_board(self, side, rect):
        """rect None = delete. New dicts each time: the main thread may be iterating the old ones."""
        slots = dict(self.sort_cfg.get('slots', {}))
        if rect is None:
            slots.pop(side, None)
        else:
            slots[side] = rect
        cfg = dict(self.sort_cfg)
        cfg['slots'] = slots
        self.sort_cfg = cfg
        json.dump(cfg, open(sort_check.CFG_PATH, 'w'), indent=1)


PAGE = """<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>MechDog 라인 + 검사 미션 (Pi)</title>
<style>
:root{color-scheme:dark}body{margin:0;font-family:"Segoe UI",system-ui,sans-serif;background:#0d1117;color:#e6edf3}
header{padding:10px 16px;background:#161b22;border-bottom:1px solid #30363d;display:flex;gap:10px;align-items:center;flex-wrap:wrap}
h1{font-size:15px;margin:0}button{background:#21262d;border:1px solid #30363d;color:#e6edf3;border-radius:6px;padding:6px 12px;font-size:13px;cursor:pointer}
button.on{background:#238636;border-color:#238636}#st{font:13px ui-monospace,Consolas,monospace;color:#8b949e}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(460px,1fr));gap:14px;padding:14px}.panel{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:10px}h2{font-size:14px;margin:0 0 8px}.wrap{position:relative}.info{font-size:13px;margin-top:8px;color:#8b949e}.tools{font-size:12.5px;line-height:1.9;color:#8b949e;margin-top:6px}
img{width:100%%;aspect-ratio:4/3;object-fit:contain;background:#010409;image-rendering:pixelated;border:1px solid #30363d;border-radius:8px;display:block}
canvas{position:absolute;left:0;top:0;cursor:default;touch-action:none}canvas.arm{cursor:crosshair}
.zone{border:1px solid #30363d;border-radius:8px;padding:6px 8px;margin:6px 0}.zone button{margin:2px 4px 2px 0}
button.zl{border-color:#3fb950}button.zr{border-color:#f85149}button.zl.armed{background:#238636}button.zr.armed{background:#da3633}
.ban{margin:14px 14px 0;border-radius:12px;padding:14px 20px;background:#21262d;border:2px solid #30363d;display:flex;gap:24px;align-items:center;flex-wrap:wrap}
#bv{font-size:46px;font-weight:800;letter-spacing:1px;min-width:260px}#bs{font-size:15px;line-height:1.7;color:#c9d1d9}
.ban.K{background:#0f2e18;border-color:#3fb950}.ban.K #bv{color:#3fb950}.ban.X{background:#3a1214;border-color:#f85149}.ban.X #bv{color:#f85149}
.ban.W{background:#2d2408;border-color:#d29922}.ban.W #bv{color:#e3b341}
#log{font:12px ui-monospace,Consolas,monospace;color:#8b949e;white-space:pre;max-height:180px;overflow:auto;margin-top:8px;background:#0d1117;border-radius:6px;padding:6px}
.v{font-size:22px;font-weight:700;color:#e6edf3}.K{color:#3fb950}.X{color:#f85149}.I{color:#58a6ff}
</style></head><body>
<header><h1>MechDog 라인 + 검사 미션</h1>
<button data-m="sort">정품/불량 분류</button><button data-m="hazard">위험물 확보</button>
<button data-m="vest">안전조끼</button><button data-m="off">끄기</button>
<label style="font-size:13px"><input type="checkbox" id="auto"> 검은 네모에서만 피드백</label>
<label style="font-size:13px"><input type="checkbox" id="lane"> 차선 조향</label><button id="go">출발</button><button id="stop">정지</button><span style="flex:1"></span><span id="st">...</span></header>
<div id="banner" class="ban"><div id="bv">-</div><div id="bs">...</div></div>
<main>
<section class="panel"><h2>바닥 카메라 · 라인 따라가기</h2><img id="b" src="/bottom">
<div class="info" id="binfo">...</div></section>
<section class="panel"><h2>옆면 카메라 · 검사 미션</h2><div class="wrap"><img id="v" src="/stream"><canvas id="c"></canvas></div>
<div class="info">판정: <span id="verdict" class="v">-</span> <span id="fb"></span></div>
<div class="tools"><button id="bg">배경 저장</button> 장면을 비운 상태에서 (분류: 두 보드 비우기 / 위험물: 테이블 비우기)
<div id="boards" class="zone"><b>분류 구역 지정</b>
<button id="bl" class="zl">L 정품 구역 그리기</button><button id="br" class="zr">R 불량 구역 그리기</button>
<button id="bx">취소</button><button id="dl">L 지우기</button><button id="dr">R 지우기</button>
<div id="zinfo" style="font:12px ui-monospace,Consolas,monospace">L: -   R: -</div>
버튼을 누른 뒤 옆면 영상 위에서 드래그하세요 (터치도 됨). 저장된 구역은 영상 위에 점선으로 보여요.</div>
<div id="log"></div>
초록 + 삐-삐 + "working complete" = 통과 · 빨강 + 삐— = 불량/위험 · 파랑 = 대기 (판정이 1~1.5초 유지돼야 로봇에 보냄)</div></section>
</main>
<script>
const st=document.getElementById('st'),img=document.getElementById('v'),c=document.getElementById('c'),g=c.getContext('2d');
let arm=null,start=null;
function fit(){if(c.width!==img.clientWidth||c.height!==img.clientHeight){c.width=img.clientWidth;c.height=img.clientHeight;drawZones();}}
img.onload=fit;window.onresize=fit;setInterval(fit,1000);
img.onerror=()=>setTimeout(()=>img.src='/stream?'+Date.now(),2000);
const bimg=document.getElementById('b');bimg.onerror=()=>setTimeout(()=>bimg.src='/bottom?'+Date.now(),2000);
async function call(u){const r=await fetch(u,{method:'POST'});st.textContent=await r.text();}
document.querySelectorAll('[data-m]').forEach(b=>b.onclick=()=>call('/mission?m='+b.dataset.m));
document.getElementById('bg').onclick=()=>call('/background');
const autoEl=document.getElementById('auto');autoEl.onchange=()=>call('/auto?on='+(autoEl.checked?1:0));
const laneEl=document.getElementById('lane');laneEl.onchange=()=>call('/lane?on='+(laneEl.checked?1:0));
document.getElementById('go').onclick=()=>call('/go');document.getElementById('stop').onclick=()=>call('/stop');
let slots={},mission='';
function setArm(a){arm=a;start=null;c.classList.toggle('arm',!!a);
 document.getElementById('bl').classList.toggle('armed',a==='L');document.getElementById('br').classList.toggle('armed',a==='R');
 st.textContent=a?(a==='L'?'L(정품) 구역을 영상 위에서 드래그':'R(불량) 구역을 영상 위에서 드래그'):'';drawZones();}
async function armSide(a){if(mission!=='sort'){await call('/mission?m=sort');mission='sort';}setArm(a);}
document.getElementById('bl').onclick=()=>armSide('L');
document.getElementById('br').onclick=()=>armSide('R');
document.getElementById('bx').onclick=()=>setArm(null);
document.getElementById('dl').onclick=()=>call('/board?side=L&clear=1');
document.getElementById('dr').onclick=()=>call('/board?side=R&clear=1');
document.addEventListener('keydown',e=>{if(e.key==='Escape')setArm(null);});
function pos(e){const r=c.getBoundingClientRect();
 return[Math.max(0,Math.min(%(W)d,(e.clientX-r.left)*%(W)d/r.width)),Math.max(0,Math.min(%(H)d,(e.clientY-r.top)*%(H)d/r.height))];}
function box(r,col,label,dash){const sx=c.width/%(W)d,sy=c.height/%(H)d;g.setLineDash(dash?[6,4]:[]);g.strokeStyle=col;g.lineWidth=2;
 g.strokeRect(r[0]*sx,r[1]*sy,r[2]*sx,r[3]*sy);g.setLineDash([]);g.fillStyle=col;g.font='bold 14px sans-serif';g.fillText(label,r[0]*sx+4,r[1]*sy+16);}
function drawZones(p){g.clearRect(0,0,c.width,c.height);if(mission!=='sort'&&!arm)return;
 if(slots.L)box(slots.L,'#3fb950','L 정품',true);if(slots.R)box(slots.R,'#f85149','R 불량',true);
 if(start&&p)box([Math.min(start[0],p[0]),Math.min(start[1],p[1]),Math.abs(p[0]-start[0]),Math.abs(p[1]-start[1])],arm==='L'?'#7ee787':'#ff7b72',arm,false);}
c.onpointerdown=e=>{if(!arm)return;c.setPointerCapture(e.pointerId);start=pos(e);e.preventDefault();};
c.onpointermove=e=>{if(start)drawZones(pos(e));};
c.onpointerup=e=>{if(!start)return;const p=pos(e);const x=Math.round(Math.min(p[0],start[0])),y=Math.round(Math.min(p[1],start[1]));
 const w=Math.round(Math.abs(p[0]-start[0])),h=Math.round(Math.abs(p[1]-start[1]));const a=arm;start=null;
 if(w>4&&h>4){slots[a]=[x,y,w,h];call(`/board?side=${a}&x=${x}&y=${y}&w=${w}&h=${h}`);setArm(null);}else{st.textContent='너무 작아요 - 다시 드래그';drawZones();}};
setInterval(async()=>{try{const j=await (await fetch('/state')).json();
 if(window._down){window._down=false;img.src='/stream?'+Date.now();bimg.src='/bottom?'+Date.now();}
 document.querySelectorAll('[data-m]').forEach(b=>b.classList.toggle('on',b.dataset.m===j.mission));
 if(document.activeElement!==autoEl)autoEl.checked=j.auto;
 if(document.activeElement!==laneEl)laneEl.checked=j.lane;
 const v=document.getElementById('verdict');v.textContent=(j.verdict||'-')+(j.at_square?'  (미션 지점)':'');v.className='v '+(j.sent||'');
 const K={OK:'통과 (정품)',FAIL:'불량',CLEAR:'비어 있음',SECURED:'확보',HAZARD:'위험',PASS:'통과',NOBODY:'사람 없음'};
 const POS=['OK','SECURED','PASS'],NEG=['FAIL','HAZARD'];
 const shown=j.verdict||j.raw;const ban=document.getElementById('banner');
 let cls=POS.includes(shown)?'K':NEG.includes(shown)?'X':'';if(j.at_square&&!cls)cls='W';ban.className='ban '+cls;
 document.getElementById('bv').textContent=j.mission==='off'?'미션 꺼짐':(shown?(K[shown]||shown):'판정 없음');
 const robot=(j.bottom&&j.bottom.robot)||'-';
 document.getElementById('bs').innerHTML='확정 판정: <b>'+(j.verdict||'-')+'</b> · 지금 보이는 것: <b>'+(j.raw||'-')+'</b>'+(j.why?' ('+j.why+')':'')+
  '<br>로봇: <b>'+robot+'</b>'+(j.at_square?' · <b style="color:#e3b341">검은 네모 스테이션</b>':'')+
  '<br>로봇에 보낸 피드백: <b>'+(j.sent||'-')+'</b>'+(j.sent_ago!==null?' ('+j.sent_ago+'초 전)':'');
 document.getElementById('log').textContent=(j.events||[]).slice().reverse().join('\\n');
 document.getElementById('fb').textContent='로봇에 보낸 피드백: '+(j.sent||'-')+'   카메라: '+(j.camera_ok?'수신 중':'끊김')+'   '+j.fps+' fps   카메라→파이 지연 '+(j.side_age_ms===null?'-':j.side_age_ms+' ms');
 mission=j.mission;if(!start){slots=j.slots||{};drawZones();}
 document.getElementById('zinfo').textContent='L: '+(slots.L?slots.L.join(','):'없음')+'   R: '+(slots.R?slots.R.join(','):'없음')+'   (x,y,w,h / %(W)dx%(H)d)';
 const b=j.bottom;document.getElementById('binfo').textContent='로봇: '+b.robot+'   카메라: '+(b.camera_ok?'수신 중':'끊김')+'   선: '+(b.found===null?'-':(b.found?('보임, 오차 '+b.error.toFixed(2)):'안 보임'))+'   카메라→파이 지연 '+(b.age_ms==null?'-':b.age_ms+' ms')+(b.steer==null?'':'   차선 조향 '+(b.steer>0?'+':'')+b.steer+(b.lane?' (보내는 중)':' (꺼짐)'));}catch(e){window._down=true;}},500);
</script></body></html>""" % {'W': W, 'H': H}


def main():
    global ROBOT_ADDR, LANE_SIGN, LANE_GAIN, LANE_BIAS
    ap = argparse.ArgumentParser()
    ap.add_argument('--mission', default='sort', choices=['sort', 'hazard', 'vest', 'off'])
    ap.add_argument('--continuous', action='store_true',
                    help='send feedback whenever the verdict changes (default: only while the robot waits on a black square)')
    ap.add_argument('--source', default='http://192.168.0.16:81/stream')
    ap.add_argument('--robot', default='mechdog.local')
    ap.add_argument('--bottom', default='http://192.168.0.15:81/stream', help='bottom camera stream (line view)')
    ap.add_argument('--http-port', type=int, default=8080)
    ap.add_argument('--lane', action='store_true', help='send lane steering (A<angle>) to the robot from the start')
    ap.add_argument('--lane-sign', type=int, default=LANE_SIGN, choices=[-1, 1])
    ap.add_argument('--lane-gain', type=float, default=LANE_GAIN)
    ap.add_argument('--lane-bias', type=int, default=LANE_BIAS, help='straight-walk correction (- = right)')
    args = ap.parse_args()
    ROBOT_ADDR = RobotAddr(args.robot)
    LANE_SIGN, LANE_GAIN, LANE_BIAS = args.lane_sign, args.lane_gain, args.lane_bias

    os.makedirs(os.path.join(HERE, 'logs'), exist_ok=True)
    logf = open(os.path.join(HERE, 'logs', time.strftime('mission_%Y%m%d_%H%M%S.txt')), 'a', encoding='utf-8')

    def log(msg):
        line = '%s %s' % (time.strftime('%H:%M:%S'), msg)
        try:
            state['events'] = (state['events'] + [line])[-12:]
        except NameError:
            pass
        print(line, flush=True)
        logf.write(line + '\n')
        logf.flush()

    missions = Missions()
    robot = Robot(args.robot, log)
    cam = sort_check.MjpegCamera(args.source)
    lock = threading.Lock()
    state = {'mission': args.mission, 'verdict': None, 'sent': None, 'camera_ok': False, 'fps': 0,
             'jpg': None, 'bottom_jpg': None, 'frame': None, 'reset': True,
             'auto': not args.continuous, 'at_square': False, 'raw': None, 'why': '',
             'events': [], 'sent_at': None, 'lane': args.lane}
    new_jpg = threading.Condition()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _text(self, text, code=200, ctype='text/plain; charset=utf-8'):
            body = text.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/':
                return self._text(PAGE, ctype='text/html; charset=utf-8')
            if u.path == '/state':
                with lock:
                    s = {k: state[k] for k in ('mission', 'verdict', 'sent', 'camera_ok', 'fps', 'auto', 'at_square',
                                               'raw', 'why', 'events', 'lane')}
                    s['sent_ago'] = round(time.time() - state['sent_at'], 1) if state['sent_at'] else None
                    s['bottom'] = bottom.info if bottom else {}
                    s['slots'] = missions.sort_cfg.get('slots', {})
                    _, age = cam.latest_age()
                    s['side_age_ms'] = int(age * 1000) if age != float('inf') else None
                return self._text(json.dumps(s), ctype='application/json')
            if u.path in ('/stream', '/bottom'):
                key = 'jpg' if u.path == '/stream' else 'bottom_jpg'
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                last, t_sent = None, 0.0
                try:
                    while True:
                        wait = 1.0 / VIEW_FPS - (time.monotonic() - t_sent)
                        if wait > 0:
                            time.sleep(wait)             # rate cap first ...
                        with new_jpg:
                            if state[key] is last:
                                new_jpg.wait(2.0)
                            jpg = state[key]             # ... then the NEWEST picture
                        if jpg is None or jpg is last:
                            continue
                        last = jpg
                        t_sent = time.monotonic()
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(jpg))
                        self.wfile.write(jpg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self._text('not found', 404)

        def do_POST(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            if u.path == '/mission' and q.get('m') in ('sort', 'hazard', 'vest', 'off'):
                with lock:
                    state['mission'], state['reset'] = q['m'], True
                log('mission -> %s' % q['m'])
                return self._text('미션: ' + q['m'])
            if u.path == '/auto':
                with lock:
                    state['auto'], state['reset'] = q.get('on') == '1', True
                log('auto (black square only) -> %s' % state['auto'])
                return self._text('검은 네모에서만 피드백: ' + ('켜짐' if state['auto'] else '꺼짐 (판정이 바뀔 때마다)'))
            if u.path == '/lane':
                with lock:
                    state['lane'] = q.get('on') == '1'
                log('lane steering -> %s' % state['lane'])
                return self._text('차선 조향: ' + ('켜짐 (로봇에 조향 보내는 중 - 출발 누르면 차선 주행)' if state['lane'] else '꺼짐'))
            if u.path == '/go':
                robot.send('G')
                return self._text('출발 명령 보냄')
            if u.path == '/stop':
                robot.send('S')
                return self._text('정지 명령 보냄')
            if u.path == '/background':
                with lock:
                    frame, name = state['frame'], state['mission']
                if frame is None:
                    return self._text('카메라 영상 없음', 409)
                ok = missions.save_background(name, frame)
                log('background saved for %s: %s' % (name, ok))
                return self._text('배경 저장됨 (%s)' % name if ok else '이 미션은 배경을 쓰지 않아요')
            if u.path == '/board' and q.get('side') in ('L', 'R') and q.get('clear'):
                missions.set_board(q['side'], None)
                log('sort board %s cleared' % q['side'])
                return self._text('보드 %s 지움' % q['side'])
            if u.path == '/board' and q.get('side') in ('L', 'R'):
                try:
                    rect = [int(q['x']), int(q['y']), int(q['w']), int(q['h'])]
                except (KeyError, ValueError):
                    return self._text('x, y, w, h 가 필요해요', 400)
                missions.set_board(q['side'], rect)
                log('sort board %s = %s' % (q['side'], rect))
                return self._text('보드 %s 저장 %s' % (q['side'], rect))
            self._text('bad request', 400)

    def publish_bottom(jpg):
        with new_jpg:
            state['bottom_jpg'] = jpg
            new_jpg.notify_all()

    bottom = BottomView(args.bottom, args.robot, publish_bottom) if args.bottom else None
    if bottom:
        bottom.missions_on = lambda: state['mission'] != 'off'
        bottom.lane_on = lambda: state['lane']

        def prime(addr):
            if state['lane']:
                bottom.hold = False
                for _ in range(3):
                    robot.sock.sendto(b'A%d' % bottom.angle, addr)
                    time.sleep(0.04)
        robot.before_go = prime
    server = ThreadingHTTPServer(('0.0.0.0', args.http_port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    log('web page: http://%s.local:%d/  camera %s  robot %s' % (socket.gethostname(), args.http_port, args.source, args.robot))

    stab, last_code, frames, t_fps = None, None, 0, time.monotonic()
    blank = np.zeros((H, W, 3), np.uint8)
    last_stamp, last_shown, lost = None, None, False
    phase, t_phase = 'walk', 0.0                 # lane-mode station state: walk / station / go_wait / leave

    def send(code):
        nonlocal last_code
        if code != last_code:
            robot.send(code)
            last_code = code
            with lock:
                state['sent'] = code
                state['sent_at'] = time.time()
            log('-> robot %s' % code)

    try:
        while True:
            with lock:
                name, reset, auto = state['mission'], state['reset'], state['auto']
                state['reset'] = False
            if bottom and state['lane'] and name != 'off':
                # lane mode: the laptop/Pi runs the station (robot only walks + plays K/X feedback)
                now = time.monotonic()
                if phase == 'walk' and bottom.sq_n >= SQ_STOP_FRAMES:
                    bottom.hold = True                   # no more steering ...
                    robot.send('S')                      # ... and stop now
                    robot.send('I')                      # arrival: blue eyes + tick (melody only in robot-run line mode)
                    phase, t_phase = 'station', now
                    log('black square -> stop, %s inspection' % name)
                elif phase == 'station' and last_code == 'K':
                    phase, t_phase = 'go_wait', now
                    log('pass -> go in %.0f s' % MISSION_RESUME_S)
                elif phase == 'station' and now - t_phase >= MISSION_TIMEOUT_S:
                    robot.send('X')                      # no verdict for 20 s -> negative feedback, keep waiting
                    t_phase = now
                    log('no verdict for %d s -> X' % MISSION_TIMEOUT_S)
                elif phase == 'go_wait' and now - t_phase >= MISSION_RESUME_S:
                    bottom.hold = False                  # steering again first (robot needs it fresh) ...
                    time.sleep(0.3)
                    robot.send('G')                      # ... then go
                    phase, t_phase = 'leave', now
                    log('leaving the square')
                elif (phase in ('walk', 'leave') and bottom.robot_raw.startswith('멈춤: 차선 명령 끊김')
                      and now - t_phase > 3 and now - bottom.angle_t < 0.5):   # only while the lines are seen
                    robot.send('G')                      # Wi-Fi gap stopped the robot -> walk on
                    t_phase = now
                    log('lane command gap stopped the robot -> G again')
                elif phase == 'leave' and bottom.nsq_n >= SQ_CLEAR_FRAMES and now - t_phase > 2:
                    phase = 'walk'
                    log('square passed - next square stops again')
                at_sq = phase == 'station'
            else:
                if bottom:
                    bottom.hold = False
                phase = 'walk'
                at_sq = bool(bottom) and bottom.robot_raw.startswith('미션 지점')
            if at_sq != state['at_square']:
                with lock:
                    state['at_square'] = at_sq
                if at_sq:
                    log('robot on black square -> %s inspection' % name)
                    reset = True                     # fresh verdict for every square
                else:
                    log('robot left the square')
            if reset:
                stab = Stabilizer(missions.stable_s(name))
                last_code = None
                if name == 'off':
                    send('I')
            frame, age = cam.latest()
            ok = frame is not None and age <= STALE_S
            if ok and cam.stamp == last_stamp and not reset:
                time.sleep(0.01)                     # no new camera frame yet
                continue
            if frame is None or age > LOST_S:
                if not lost:
                    log('camera lost')
                    lost = True
                    stab = Stabilizer(missions.stable_s(name))
                if name != 'off' and not auto:
                    send('I')
                shown = blank.copy()
                cv2.putText(shown, 'NO CAMERA ' + args.source.split('/')[2], (8, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                time.sleep(0.2)
            elif not ok:                             # short Wi-Fi gap: keep the last picture, no new verdict
                shown = last_shown.copy() if last_shown is not None else blank.copy()
                cv2.putText(shown, 'DELAY %.1fs' % age, (shown.shape[1] - 150, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
                time.sleep(0.2)
            else:
                if lost:
                    log('camera back')
                    lost = False
                last_stamp = cam.stamp
                if (frame.shape[1], frame.shape[0]) != (W, H):
                    frame = cv2.resize(frame, (W, H))
                verdict, lamp, shown = missions.run(name, frame, stab.value)
                with lock:
                    state.update(raw=verdict, why=missions.why)
                if verdict and stab.update(verdict, time.monotonic()):
                    log('%s verdict %s%s' % (name, stab.value, ' (on square)' if at_sq else ''))
                    code = FEEDBACK.get(lamp.get(stab.value, 'O'), 'I')
                    if not auto:
                        send(code)
                    elif at_sq and code in ('K', 'X'):   # robot waits for K (go) / X (stay)
                        send(code)
                if auto and at_sq and last_code == 'K' and time.time() - (state['sent_at'] or 0) > K_RESEND_S:
                    robot.send('K')                      # K lost on Wi-Fi? robot still waits -> again
                    with lock:
                        state['sent_at'] = time.time()
                if auto and at_sq and last_code is None and stab.value:
                    code = FEEDBACK.get(lamp.get(stab.value, 'O'), 'I')
                    if code in ('K', 'X'):               # verdict already stable when the robot arrived
                        send(code)
                last_shown = shown
            frames += 1
            if time.monotonic() - t_fps >= 2:
                fps, frames, t_fps = round(frames / (time.monotonic() - t_fps), 1), 0, time.monotonic()
            else:
                fps = None
            jpg = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            with lock:
                state.update(camera_ok=not lost, verdict=stab.value if ok else None, frame=frame if ok else None)
                if not ok:
                    state.update(raw=None, why='camera delay' if not lost else 'no camera')
                if fps is not None:
                    state['fps'] = fps
            with new_jpg:
                state['jpg'] = jpg
                new_jpg.notify_all()
    except KeyboardInterrupt:
        log('Ctrl+C')
    finally:
        robot.send('I')
        cam.close()
        if bottom:
            bottom.close()
        server.shutdown()
        logf.close()


if __name__ == '__main__':
    sys.exit(main())
