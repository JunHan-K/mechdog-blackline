"""Sorting check with MechDog head-lamp feedback: are the right things on the right boards?

Scenario (fixed top-down camera):
  LEFT board  (bright) = GENUINE zone -> expects black-line parts (dark, low-colour)
  RIGHT board (dark)   = REJECT  zone -> expects colour balls   (bright, saturated)
A colour ball = a defective item, so it belongs on the RIGHT board; a black-line part belongs LEFT.

Verdict (green only when BOTH boards are right):
  OK    -> GREEN   left has a black-line part and no ball, AND right has a ball and no black-line part
  FAIL  -> RED     anything on the wrong board, or a board missing its expected item while the other has something
  CLEAR -> BLUE    both boards empty (idle)

  py sort_check.py                       # Wi-Fi camera stream + robot lamp (USB)
  py sort_check.py --no-robot            # screen only   --source 0 / --source img.jpg
  py sort_check.py --source http://192.168.0.15:81/stream   # explicit camera IP
  py sort_check.py --selftest            # synthetic test, no camera / robot

Setup in the window (fixed camera, once):
  l + drag  = LEFT board region    r + drag = RIGHT board region   (saved to sort_config.json)
  b         = save empty-boards background (optional, improves black-line detection on the dark board)
  f freeze, q/ESC quit."""
import argparse
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'tools'))
from vest_check import Stabilizer, open_source, SCALE, STALE_S  # noqa: E402


class MjpegCamera:
    """Threaded MJPEG reader over plain HTTP (the ESP32 stream that cv2.VideoCapture can't read).
    The camera is in STA mode on this same LAN, so no Wi-Fi switching -- just read the URL."""

    def __init__(self, url):
        self.url, self.frame, self.stamp, self.running = url, None, 0.0, True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            r = None
            try:
                r = urllib.request.urlopen(self.url, timeout=5)
                data = b''
                while self.running:
                    # read1: whatever has arrived (up to 64 KB) without waiting for a full buffer
                    chunk = r.read1(65536) if hasattr(r, 'read1') else r.read(4096)
                    if not chunk:
                        break
                    data += chunk
                    # newest COMPLETE jpeg in the buffer; older ones are skipped (no backlog -> no delay)
                    b = data.rfind(b'\xff\xd9')
                    if b < 0:
                        if len(data) > 500000:
                            data = data[-100000:]
                        continue
                    a = data.rfind(b'\xff\xd8', 0, b)
                    if a < 0:
                        data = data[b + 2:]
                        continue
                    jpg, data = data[a:b + 2], data[b + 2:]
                    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        with self.lock:
                            self.frame, self.stamp = img, time.monotonic()
                            self.count = getattr(self, 'count', 0) + 1
            except Exception:
                time.sleep(0.5)
            finally:
                if r is not None:
                    try:
                        r.close()                    # release the ESP32's stream slot promptly
                    except Exception:
                        pass

    def latest_age(self):
        """-> (None, age seconds) without copying the frame"""
        with self.lock:
            return None, (float('inf') if self.frame is None else time.monotonic() - self.stamp)

    def latest(self):
        with self.lock:
            if self.frame is None:
                return None, float('inf')
            return self.frame.copy(), time.monotonic() - self.stamp

    def close(self):
        self.running = False


def open_stream(src, log=print):
    if os.path.isfile(src) or src.isdigit():
        return open_source(src, log)                 # still image / webcam
    if src.startswith('http'):
        cam = MjpegCamera(src)
        return cam.latest, cam.close
    return open_source(src, log)

CFG_PATH = os.path.join(HERE, 'sort_config.json')
BG_PATH = os.path.join(HERE, 'sort_bg.png')

# Colour-only detection (no background reference): the camera's GC2145 sensor ignores every exposure /
# white-balance control, so the scene stays warm-orange and over-exposed. The trick is to gray-world
# white-balance EACH board ROI, which pushes the orange cast to a low hue (~H20) and leaves the balls
# (green/blue/red) at H40..165 -- so a round, saturated blob in that hue band is a ball, and the warm
# background is excluded by hue alone. A black-line "part" is dark marks sitting on a bright card that
# DOMINATES the ROI (a small white strip on the dark reject board is not a card).
BALL_HUE_LO = 40     # ball colour: hue at least this after per-ROI white balance (above the orange cast)
BALL_HUE_HI = 165    # ball colour: hue at most this (below the wrap back to orange/red)
BALL_S = 70          # ball colour: saturation at least this (after white balance)
BALL_V = 70          # ball colour: value at least this
COLOURS_NEEDED = ('red', 'green', 'blue')   # reject (balls) board must show all of these colours, else FAIL
COLOUR_FRAC = 0.03   # a colour 'is there' when this share of the board ROI has it (after white balance)
COLOUR_BANDS = {'green': (30, 85), 'blue': (90, 135)}   # hue ranges (OpenCV 0..179); red = wrap, see RED_S
RED_S = 150          # red ball: hue wraps (H<=8 or H>=168) -> needs this much saturation to beat the orange cast
MIN_BALL = 0.010     # ball blob area / board area
BALL_FILL = 0.45     # ball: mask fills at least this fraction of its bounding box (roundish)
BALL_ASPECT = 2.4    # ball: bounding box no more elongated than this (a couple of touching balls still pass)
CARD_BRIGHT_FRAC = 0.45  # a genuine (black-line-on-white) card must fill at least this much of the ROI
PART_DARK_MARGIN = 55    # part marks are this much darker than the card's bright level (V90)
MIN_DARK = 0.006     # a dark-mark component this big (fraction of board area) counts as part structure
HUE_NAMES = [(12, 'orange'), (45, 'yellow'), (85, 'green'), (135, 'blue'), (165, 'red')]
STABLE_S = 1.0

# The GC2145 sensor does not reliably honour the configured frame size, so the stream can arrive
# at 160x120 or 320x240 depending on the boot. Resize every frame to this canonical size so the
# stored ROIs (defined on a 320x240 view) always line up, whatever resolution the camera sends.
WORK_W, WORK_H = 320, 240

LAMP = {'OK': 'G', 'FAIL': 'E', 'CLEAR': 'O'}  # green=correct, red=wrong, off=empty/idle
COL = {'OK': (0, 200, 0), 'FAIL': (0, 0, 255), 'CLEAR': (255, 120, 0)}


def gray_world(img):
    """Neutralise the warm-orange cast of one ROI so ball colours separate from the background."""
    b, g, r = cv2.split(img.astype(np.float32))
    mb, mg, mr = max(b.mean(), 1.0), max(g.mean(), 1.0), max(r.mean(), 1.0)
    k = (mb + mg + mr) / 3.0
    return cv2.merge([np.clip(b * k / mb, 0, 255), np.clip(g * k / mg, 0, 255),
                      np.clip(r * k / mr, 0, 255)]).astype(np.uint8)


def hue_name(h):
    if h <= 8 or h >= 168:
        return 'red'
    for lim, name in HUE_NAMES:
        if h <= lim:
            return name
    return 'red'


def analyse_board(frame, rect, bg=None):
    """Within one board rectangle, colour-only (no background reference):
      - ball  = a round, saturated blob whose hue (after per-ROI white balance) is off the orange cast
      - part  = dark 'black-line' marks sitting on a bright card that dominates the ROI
    bg is accepted for signature compatibility but ignored (the GC2145 camera can't hold a stable
    exposure, so a stored background is unreliable; see the notes by the constants)."""
    x, y, w, h = rect
    sub = frame[y:y + h, x:x + w]
    if sub.size == 0:
        return {'balls': [], 'dark': [], 'ball': False, 'genuine': False, 'colours': [], 'shares': {}}
    area = float(w * h)
    k = np.ones((3, 3), np.uint8)

    # --- balls: hue off the orange cast, after white-balancing THIS ROI ---
    wb = gray_world(sub)
    hsv = cv2.cvtColor(wb, cv2.COLOR_BGR2HSV)
    Hh, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    colour = (((Hh >= BALL_HUE_LO) & (Hh <= BALL_HUE_HI) & (S >= BALL_S) & (V >= BALL_V)) |
              (((Hh <= 8) | (Hh >= 168)) & (S >= RED_S) & (V >= BALL_V))).astype(np.uint8) * 255   # + red balls
    colour = cv2.morphologyEx(colour, cv2.MORPH_OPEN, k)
    colour = cv2.morphologyEx(colour, cv2.MORPH_CLOSE, k)
    balls = []
    nc, lbl, stats, _ = cv2.connectedComponentsWithStats(colour)
    for i in range(1, nc):
        cx0, cy0, cw, ch, ca = (int(v) for v in stats[i])
        if ca < MIN_BALL * area:
            continue
        fill = ca / float(max(1, cw * ch))
        aspect = max(cw / max(1, ch), ch / max(1, cw))
        if fill >= BALL_FILL and aspect <= BALL_ASPECT:
            hmed = int(np.median(Hh[lbl == i]))
            balls.append((cx0 + x, cy0 + y, cw, ch, hue_name(hmed)))

    # --- part: dark marks on a bright card that fills most of the ROI (raw V, no WB) ---
    Vr = cv2.cvtColor(sub, cv2.COLOR_BGR2HSV)[:, :, 2]
    v90 = float(np.percentile(Vr, 90))
    bright = (Vr >= max(170.0, v90 - 25)).astype(np.uint8)
    darks = []
    if bright.mean() >= CARD_BRIGHT_FRAC:                       # a real card, not a small white strip
        near_card = cv2.dilate(bright, np.ones((9, 9), np.uint8))
        dark = ((Vr < v90 - PART_DARK_MARGIN) & (near_card > 0)).astype(np.uint8) * 255
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        nd, dlbl, dstats, _ = cv2.connectedComponentsWithStats(dark)
        for i in range(1, nd):
            dx, dy, dw, dh, da = (int(v) for v in dstats[i])
            if da >= MIN_DARK * area:
                darks.append((dx + x, dy + y, dw, dh))
    # --- colour presence (pixel share, no blob splitting: touching balls still count) ---
    colours, shares = [], {}
    sat = (V >= BALL_V)
    shares['red'] = float((((Hh <= 8) | (Hh >= 168)) & (S >= RED_S) & sat).mean())
    for name, (lo, hi) in COLOUR_BANDS.items():
        shares[name] = float(((Hh >= lo) & (Hh <= hi) & (S >= BALL_S) & sat).mean())
    colours = [n for n in COLOURS_NEEDED if shares.get(n, 0) >= COLOUR_FRAC]
    return {'balls': balls, 'dark': darks, 'ball': bool(balls), 'genuine': bool(darks),
            'colours': colours, 'shares': {k: round(v, 3) for k, v in shares.items()}}


def evaluate(frame, cfg, bg=None):
    res = {'verdict': None, 'why': 'setup: l/r + drag the two boards', 'L': None, 'R': None}
    slots = cfg.get('slots', {})
    if 'L' not in slots or 'R' not in slots:
        return res
    L = analyse_board(frame, slots['L'], bg)
    R = analyse_board(frame, slots['R'], bg)
    res['L'], res['R'] = L, R
    left_ok = L['genuine'] and not L['ball']
    right_ok = len(R['colours']) == len(COLOURS_NEEDED)   # all colours there: paper/shadows behind balls are not a 'part'
    R_part = R['genuine'] and not right_ok
    any_item = L['ball'] or L['genuine'] or R['ball'] or R_part
    if not any_item:
        res.update(verdict='CLEAR', why='both boards empty')
    elif left_ok and right_ok:
        res.update(verdict='OK', why='genuine left, reject right')
    else:
        why = []
        if L['ball']:
            why.append('ball on genuine board')
        if R_part:
            why.append('part on reject board')
        if not L['genuine']:
            why.append('no part on genuine board')
        if len(R['colours']) < len(COLOURS_NEEDED):
            why.append('reject board missing %s' % '/'.join(c for c in COLOURS_NEEDED if c not in R['colours']))
        res.update(verdict='FAIL', why=', '.join(why))
    return res


def draw(frame, res, cfg, shown, drag=None):
    out = cv2.resize(frame, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)

    def up(v):
        return int(v * SCALE)

    for key, label, col in (('L', 'GENUINE (parts)', (0, 220, 0)), ('R', 'REJECT (balls)', (200, 120, 0))):
        if key in cfg.get('slots', {}):
            x, y, w, h = cfg['slots'][key]
            cv2.rectangle(out, (up(x), up(y)), (up(x + w), up(y + h)), col, 2)
            cv2.putText(out, label, (up(x) + 4, up(y) + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    for side in ('L', 'R'):
        b = res.get(side)
        if not b:
            continue
        for bx, by, bw, bh, name in b['balls']:
            cv2.rectangle(out, (up(bx), up(by)), (up(bx + bw), up(by + bh)), (0, 255, 255), 2)
            cv2.putText(out, name, (up(bx), up(by) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        for dx, dy, dw, dh in b['dark']:
            cv2.rectangle(out, (up(dx), up(dy)), (up(dx + dw), up(dy + dh)), (255, 255, 255), 2)
    if drag:
        (x0, y0), (x1, y1) = drag
        cv2.rectangle(out, (up(x0), up(y0)), (up(x1), up(y1)), (0, 255, 255), 1)
    cv2.putText(out, f'{shown or "..."}', (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, COL.get(shown, (200, 200, 200)), 2)
    cv2.putText(out, res.get('why', ''), (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return out


def selftest():
    ok = True

    # Colour-only detector: a 'part' is a bright card (fills the ROI) with black lines; a 'ball' is a
    # round saturated green/blue blob on a darker board. A part carries its bright card wherever it is
    # placed, so a part on the reject board still reads as a card. 'empty' is a plain mid-grey board.
    def board(kind):
        if kind == 'part':
            img = np.full((80, 80, 3), (215, 215, 215), np.uint8)       # white card
            for yy in (26, 40, 54):
                cv2.line(img, (14, yy), (66, yy), (20, 20, 20), 4)      # black lines
        elif kind in ('ball', 'ball2'):                                 # 3 balls / only 2 balls
            img = np.full((80, 80, 3), (60, 60, 60), np.uint8)          # dark board
            cols = ((60, 190, 40), (200, 80, 30), (30, 30, 210))       # green, blue, red (BGR)
            for (cx, cy), c in list(zip(((22, 22), (58, 22), (40, 58)), cols))[:3 if kind == 'ball' else 2]:
                cv2.circle(img, (cx, cy), 14, c, -1)
        else:
            img = np.full((80, 80, 3), (120, 120, 120), np.uint8)       # empty board
        return img

    def scene(left, right):
        f = np.full((120, 240, 3), (110, 110, 110), np.uint8)
        f[20:100, 20:100] = board(left)
        f[20:100, 140:220] = board(right)
        return f

    cfg = {'slots': {'L': [20, 20, 80, 80], 'R': [140, 20, 80, 80]}}
    cases = [(('part', 'ball'), 'OK'), (('ball', 'part'), 'FAIL'), (('part', 'part'), 'FAIL'),
             (('ball', 'ball'), 'FAIL'), (('empty', 'empty'), 'CLEAR'), (('part', 'empty'), 'FAIL'),
             (('empty', 'ball'), 'FAIL'), (('ball', 'empty'), 'FAIL'), (('part', 'ball2'), 'FAIL')]
    for (l, r), want in cases:
        v = evaluate(scene(l, r), cfg)['verdict']
        ok &= v == want
        print(f'L={l:5s} R={r:5s} -> {v:6s} {"ok" if v == want else "MISMATCH want " + want}')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='http://192.168.0.16:81/stream')
    ap.add_argument('--port', default='COM9')
    ap.add_argument('--no-robot', action='store_true')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    cfg = json.load(open(CFG_PATH)) if os.path.exists(CFG_PATH) else {'slots': {}}
    bg = cv2.imread(BG_PATH) if os.path.exists(BG_PATH) else None
    stab = Stabilizer(STABLE_S)
    ui = {'arm': None, 'start': None, 'drag': None}

    def on_mouse(ev, x, y, *_):
        if ui['arm'] is None:
            return
        x, y = min(x // SCALE, 9999), min(y // SCALE, 9999)
        if ev == cv2.EVENT_LBUTTONDOWN:
            ui['start'] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and ui['start']:
            ui['drag'] = (ui['start'], (x, y))
        elif ev == cv2.EVENT_LBUTTONUP and ui['start']:
            (x0, y0) = ui['start']
            if abs(x - x0) > 4 and abs(y - y0) > 4:
                cfg.setdefault('slots', {})[ui['arm']] = [min(x0, x), min(y0, y), abs(x - x0), abs(y - y0)]
                json.dump(cfg, open(CFG_PATH, 'w'), indent=1)
                print('board', ui['arm'], cfg['slots'][ui['arm']])
            ui.update(arm=None, start=None, drag=None)

    robot = close = None
    frozen = None
    camera_ok = True
    try:
        if not args.no_robot:
            from line_follow_pc_v2 import Robot
            robot = Robot(args.port)
            robot.start(init=False)          # lamp only, robot does not stand up / move
            robot.send('O')
            print('Robot lamp ready (off = idle; green = correct, red = wrong).')
        get_frame, close = open_stream(args.source, print)
        cv2.namedWindow('sort check')
        cv2.setMouseCallback('sort check', on_mouse)
        snap_dir = os.path.join(HERE, 'logs', time.strftime('sort_%Y%m%d_%H%M%S'))
        os.makedirs(snap_dir, exist_ok=True)
        last_snap = 0.0
        print('background:', 'loaded' if bg is not None else 'none (press b on empty boards, optional)')

        def _robot_lost(where, e):
            nonlocal robot
            print(time.strftime('%H:%M:%S'), 'ROBOT LOST (%s): %s - lamp disabled, detection continues' % (where, e))
            try:
                robot.close()
            except Exception:
                pass
            robot = None

        def lamp(code):
            if not robot:
                return
            try:
                robot.send(code)
            except Exception as e:
                _robot_lost('lamp', e)

        def poll_robot():
            if not robot:
                return
            try:
                robot.poll()
            except Exception as e:
                _robot_lost('poll', e)

        while True:
            frame, age = (frozen, 0.0) if frozen is not None else get_frame()
            poll_robot()
            if age > STALE_S:
                if camera_ok:
                    camera_ok = False
                    print(time.strftime('%H:%M:%S'), 'NO CAMERA')
                    stab = Stabilizer(STABLE_S)
                    lamp('O')
                if cv2.waitKey(30) & 0xFF in (ord('q'), 27):
                    break
                continue
            camera_ok = True
            if frame is not None and (frame.shape[1], frame.shape[0]) != (WORK_W, WORK_H):
                frame = cv2.resize(frame, (WORK_W, WORK_H))
            if bg is not None and bg.shape != frame.shape:
                bg = None
            res = evaluate(frame, cfg, bg)
            if res['verdict'] and stab.update(res['verdict'], time.monotonic()):
                print(time.strftime('%H:%M:%S'), stab.value, res['why'])
                lamp(LAMP[stab.value])
            shown = draw(frame, res, cfg, stab.value, ui['drag'])
            if 'L' not in cfg.get('slots', {}) or 'R' not in cfg.get('slots', {}):
                cv2.putText(shown, 'set boards: l + drag (left), r + drag (right)', (8, shown.shape[0] - 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            elif bg is None:
                cv2.putText(shown, 'clear BOTH boards, press b (background) for reliable detection',
                            (8, shown.shape[0] - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            if ui['arm']:
                cv2.putText(shown, f'drag the {ui["arm"]} board', (8, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 255), 2)
            cv2.imshow('sort check', shown)
            if time.monotonic() - last_snap > 2:
                last_snap = time.monotonic()
                cv2.imwrite(os.path.join(snap_dir, time.strftime('%H%M%S_view.jpg')), shown)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord('q'), 27):
                break
            if k in (ord('l'), ord('r')):
                ui['arm'] = chr(k).upper()
            if k == ord('b'):
                bg = frame.copy()
                cv2.imwrite(BG_PATH, bg)
                print(time.strftime('%H:%M:%S'), 'background saved', BG_PATH)
            if k == ord('f'):
                frozen = None if frozen is not None else frame.copy()
    finally:
        if robot:
            try:
                robot.send('O')
                time.sleep(0.1)
            except Exception:
                pass
            try:
                robot.close()
            except Exception:
                pass
        if close:
            close()
        cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
