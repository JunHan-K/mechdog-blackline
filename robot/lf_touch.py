# MechDog standalone line follower (no PC). Runs on the main ESP32 (MicroPython).
#
# The camera finds the line itself and reports it over I2C (bus 2, address 0x53):
#   - stock team LineTracking firmware: COLOURED tape (red/yellow/green/blue/purple), the colour
#     seen largest at the moment of the touch is followed. Black is NOT supported by it.
#   - custom firmware/mechdog_cam: black tape (register 0xB0). Detected automatically.
#
#   power on          -> lamp BLUE  (waiting)
#   touch             -> stand up, lamp GREEN, follow the line
#   line lost         -> turn toward last side for LOST_SEARCH_MS, then stop, lamp RED;
#                        restarts by itself when the line is seen again for STABLE_MS
#   touch again       -> stop, lamp BLUE
#   camera silent     -> stop, lamp RED (blinking)
#   RUN_LIMIT_MS      -> stop, lamp BLUE (touch to go again)
#   touch held while powering on -> program does not start (safe mode, REPL stays free)
#
# Ctrl-C from USB stops the motors and returns to the REPL.
import time
import gc
import Hiwonder
import Hiwonder_IIC

# ---- tuning (same meaning as line_follow_auto.py on the PC) ----
SIGN = 1                 # steer_calib.json "sign" (camera orientation vs. turn direction)
GAIN = 1.4               # error (-1..1) * GAIN * 4 -> turn level (-4..4)
DEADBAND = 0.07
STEP_FAST = 60           # straight stride
STEP_DROP = 6            # stride reduction per turn level
TURN_UNIT = 10           # turn per level
LOOP_MS = 50
MIN_MOVE_GAP_MS = 150
STABLE_MS = 300          # line must be seen this long before (re)starting
LOST_SEARCH_MS = 1000
CAM_STALE_MS = 700       # no new camera result this long -> stop
RUN_LIMIT_MS = 120000    # one touch = at most 2 minutes of walking
MIN_BATTERY_MV = 6800

TOUCH_PORT = 2
CAM_ADDR = 0x53
REG_LINE = 0xB0

LED_RGB = {'G': (0, 255, 0), 'E': (255, 0, 0), 'B': (0, 0, 255), 'O': (0, 0, 0)}


def log(*a):
    print('[LF]', *a)


class Lamp:
    def __init__(self):
        self.s = None
        self.cur = None
        try:
            self.s = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))
        except Exception as e:
            log('LAMP_ERR', repr(e))

    def set(self, c, force=False):
        if c == self.cur and not force:
            return
        self.cur = c
        try:
            if self.s:
                self.s.setRGB(0, *LED_RGB[c])
        except Exception as e:
            log('LAMP_ERR', repr(e))


class Touch:
    """Polarity independent: idle level is measured at start, a press is the other level."""
    def __init__(self, port):
        self.b = Hiwonder.Button(port)
        vals = []
        for _ in range(6):
            vals.append(bool(self.b.read()))
            time.sleep_ms(50)
        self.idle = vals[-1]
        self.was = False
        self.since = time.ticks_ms()

    def pressed_now(self):
        return bool(self.b.read()) != self.idle

    def clicked(self):
        """True once per press (debounced 60 ms)."""
        p = self.pressed_now()
        now = time.ticks_ms()
        if p != self.was:
            if time.ticks_diff(now, self.since) >= 60:
                self.was = p
                self.since = now
                return p
        else:
            self.since = now
        return False


COLOR_NAMES = ('red', 'yellow', 'green', 'blue', 'purple')   # ids of the stock team firmware
IMG_W = 160              # stock firmware reports boxes in a 160x120 image
MIN_BAND_W = 4           # narrower colour blobs are noise


class Cam:
    """Two camera firmwares are supported:
      'black' - custom firmware/mechdog_cam: black tape, register 0xB0 (magic 0x4C, seq, found, ..., err)
      'color' - stock team LineTracking firmware: ESP32S3Cam.line_follow(color) ->
                2 bands x [id(255=none), x1, y1, x2, y2, cx, cy] in a 160x120 image.
                It cannot see black; the colour is chosen at start (largest visible)."""
    def __init__(self):
        self.i2c = Hiwonder_IIC.IIC(2)
        self.seq = None
        self.seq_at = time.ticks_ms()
        self.found = False
        self.err = 0.0
        self.mode = 'color'
        self.color = None
        self.lib = None
        try:
            for _ in range(2):
                d = self.i2c.readfrom_mem(CAM_ADDR, REG_LINE, 8)
            if d and d[0] == 0x4C:
                self.mode = 'black'
        except Exception:
            pass
        if self.mode == 'color':
            self.lib = Hiwonder_IIC.ESP32S3Cam(self.i2c)
        log('CAMERA mode', self.mode)

    def _bands(self, color):
        try:
            d = self.lib.line_follow(color)
        except Exception:
            return None
        if not d or len(d) < 14:
            return None
        out = []
        for o in (0, 7):
            if d[o] != 255 and d[o + 3] - d[o + 1] >= MIN_BAND_W:
                out.append((d[o + 6], d[o + 5], (d[o + 3] - d[o + 1]) * max(1, d[o + 4] - d[o + 2])))
        return out          # [(cy, cx, area)]

    def pick_color(self):
        """Colour with the largest visible area (read twice: the camera answers one request late)."""
        if self.mode != 'color':
            return True
        best, best_a = None, 0
        for c in range(len(COLOR_NAMES)):
            self._bands(c)
            b = self._bands(c)
            a = sum(x[2] for x in b) if b else 0
            if a > best_a:
                best, best_a = c, a
        if best is None:
            return False
        if best != self.color:
            self._bands(best)            # flush the late answer of the last colour
        self.color = best
        log('COLOR', COLOR_NAMES[best], 'area', best_a)
        return True

    def read(self):
        """Returns True if the camera result is fresh."""
        now = time.ticks_ms()
        if self.mode == 'color':
            if self.color is None:
                self.found = False
                return True
            b = self._bands(self.color)
            if b is None:
                return time.ticks_diff(now, self.seq_at) < CAM_STALE_MS
            self.seq_at = now
            self.found = bool(b)
            if b:
                # image left = robot left (checked 2026-12-03: red ball on the left -> x 42)
                xs = [(x[1] - IMG_W / 2) / (IMG_W / 2) for x in b]
                self.err = sum(xs) / len(xs)
            return True
        try:
            d = self.i2c.readfrom_mem(CAM_ADDR, REG_LINE, 8)
        except Exception:
            d = None
        if d and d[0] == 0x4C:
            if d[1] != self.seq:
                self.seq = d[1]
                self.seq_at = now
                self.found = d[2] == 1
                e = d[6] - 256 if d[6] > 127 else d[6]
                self.err = e / 100.0
        return time.ticks_diff(now, self.seq_at) < CAM_STALE_MS


class Dog:
    def __init__(self):
        self.d = None
        self.cur = None
        self.last = time.ticks_add(time.ticks_ms(), -1000)

    def init(self):
        if self.d is None:
            g = globals()
            if g.get('dog') is not None:
                self.d = g['dog']
            else:
                from HW_MechDog import MechDog
                self.d = MechDog()
                g['dog'] = self.d
            gc.collect()
        return self.d

    def move(self, step, turn, force=False):
        if self.d is None:
            return
        now = time.ticks_ms()
        stop = step == 0 and turn == 0
        if (step, turn) == self.cur:
            return
        if not stop and not force and time.ticks_diff(now, self.last) < MIN_MOVE_GAP_MS:
            return
        try:
            self.d.move(step, turn)
            self.cur = (step, turn)
            self.last = now
        except Exception as e:
            log('MOVE_ERR', repr(e))

    def stop(self):
        self.move(0, 0)


def level_move(lvl):
    raw = -SIGN * max(-4, min(4, lvl))
    return STEP_FAST - abs(raw) * STEP_DROP, raw * TURN_UNIT


def main():
    lamp = Lamp()
    touch = Touch(TOUCH_PORT)
    if touch.pressed_now():
        log('SAFE_MODE touch held at boot -> not starting')
        lamp.set('O')
        return
    cam = Cam()
    dog = Dog()
    lamp.set('B', True)
    log('READY touch to start. battery', Hiwonder.Battery_power())

    state = 'IDLE'           # IDLE / FOLLOW / SEARCH / LOST
    run_at = seen_at = lost_at = 0
    last_err = 0.0
    blink = 0
    try:
        while True:
            now = time.ticks_ms()
            fresh = cam.read()
            found = fresh and cam.found

            if touch.clicked():
                if state == 'IDLE':
                    mv = Hiwonder.Battery_power()
                    if mv < MIN_BATTERY_MV:
                        log('LOW_BATTERY', mv)
                        lamp.set('E')
                        time.sleep_ms(800)
                        lamp.set('B')
                    elif not cam.pick_color():
                        log('NO_COLOUR_LINE visible (stock camera firmware cannot see black)')
                        for _ in range(3):
                            lamp.set('E')
                            time.sleep_ms(200)
                            lamp.set('O')
                            time.sleep_ms(200)
                        lamp.set('B')
                    else:
                        lamp.set('G')
                        dog.init()
                        state, run_at = 'LOST', now     # start like "waiting for line"
                        seen_at = 0
                        log('START battery', mv)
                else:
                    dog.stop()
                    state = 'IDLE'
                    lamp.set('B')
                    log('STOP touch')

            if state != 'IDLE':
                if time.ticks_diff(now, run_at) > RUN_LIMIT_MS:
                    dog.stop()
                    state = 'IDLE'
                    lamp.set('B')
                    log('STOP run limit')
                elif not fresh:
                    dog.stop()
                    if state != 'LOST':
                        log('CAMERA_STALE')
                    state, seen_at = 'LOST', 0
                    blink = (blink + 1) % 10
                    lamp.set('E' if blink < 5 else 'O')
                elif state == 'FOLLOW':
                    if found:
                        last_err = cam.err
                        lvl = 0 if abs(last_err) < DEADBAND else round(last_err * GAIN * 4)
                        dog.move(*level_move(lvl))
                    else:
                        state, lost_at = 'SEARCH', now
                        log('LINE_LOST err', last_err)
                elif state == 'SEARCH':
                    if found:
                        state = 'FOLLOW'
                    elif time.ticks_diff(now, lost_at) > LOST_SEARCH_MS:
                        dog.stop()
                        state, seen_at = 'LOST', 0
                        lamp.set('E')
                        log('STOP line not found')
                    else:
                        dog.move(*level_move(4 if last_err > 0 else -4))
                elif state == 'LOST':
                    if found:
                        if not seen_at:
                            seen_at = now
                        elif time.ticks_diff(now, seen_at) >= STABLE_MS:
                            state = 'FOLLOW'
                            lamp.set('G')
                            log('FOLLOW')
                    else:
                        seen_at = 0
                        if lamp.cur == 'G':
                            lamp.set('E')
            time.sleep_ms(LOOP_MS)
    finally:
        dog.stop()
        lamp.set('O')
        log('EXIT motors stopped')


main()
