"""Earbud case inspection (missing-part check) with MechDog head-lamp feedback.

Two methods side by side:
  yolo  (main)     YOLO detector trained on our own photos (models/buds.pt, classes earbud / case).
                   buds whose centre lies inside the case box are counted: 2 = OK.
  rule  (baseline) fixed camera + fixed case position (tape jig). Two slot rectangles L / R are compared
                   with a reference photo taken with both buds in. A slot that changed = bud missing.

Verdicts:  OK -> GREEN    NG_L / NG_R / NG_BOTH (left / right / both missing) -> RED    NO_CASE -> BLUE
L / R = left / right as seen in the image.

    py buds_check.py                       # ESP32-S3 camera, both methods, lamp follows yolo
    py buds_check.py --mode rule           # rule only (no torch needed)   --lamp rule: lamp follows rule
    py buds_check.py --no-robot            # screen only     --source 0 / --source img.jpg
    py buds_check.py --eval dataset/val.txt  # accuracy of both methods on labelled photos (file prefix = truth)
    py buds_check.py --selftest            # synthetic test, no camera / robot / model

Rule setup (once per camera / jig position), in the window:
  l + drag  left slot      r + drag  right slot
  s         save reference (case in the jig, BOTH buds in)   -> buds_ref.png + buds_config.json
  e         (optional) save empty table, no case             -> buds_empty.png, enables NO_CASE in rule
Keys: f freeze, q/ESC quit."""
import argparse
import json
import os
import sys
import time
from collections import Counter

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'tools'))
from vest_check import Stabilizer, open_source, SCALE, STALE_S  # noqa: E402

MODEL_PATH = os.path.join(HERE, 'models', 'buds.pt')
CFG_PATH = os.path.join(HERE, 'buds_config.json')
REF_PATH = os.path.join(HERE, 'buds_ref.png')
EMPTY_PATH = os.path.join(HERE, 'buds_empty.png')

CONF = 0.25          # yolo: minimum box confidence (ultralytics default; tune with --conf + --eval)
IMGSZ = 320          # yolo: inference size (camera frames are 320x240)
CASE_PAD = 0.10      # yolo: bud centre may lie this fraction outside the case box
DUP_IOU = 0.5        # yolo: boxes of one class overlapping more than this are one object (YOLO26 has no NMS)
DIFF_T = 30          # rule: per-pixel change vs reference
MISS_FRAC = 0.30     # rule: slot counts as missing when this fraction of its pixels changed
STABLE_S = 0.8

LAMP = {'OK': 'G', 'NG_L': 'E', 'NG_R': 'E', 'NG_BOTH': 'E', 'NO_CASE': 'B'}
COL = {'OK': (0, 200, 0), 'NG_L': (0, 0, 255), 'NG_R': (0, 0, 255), 'NG_BOTH': (0, 0, 255),
       'NO_CASE': (255, 120, 0)}
# photo file name prefix (buds_capture.py) -> correct verdict
TRUTH = {'ok': 'OK', 'missL': 'NG_L', 'missR': 'NG_R', 'empty': 'NG_BOTH', 'nocase': 'NO_CASE'}


# ---------------------------------------------------------------- yolo
def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    inter = max(0, w) * max(0, h)
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def dedupe(scored):
    """[(conf, box)] -> boxes, highest confidence first, duplicates of an already kept box dropped."""
    kept = []
    for _, b in sorted(scored, reverse=True):
        if all(iou(b, k) < DUP_IOU for k in kept):
            kept.append(b)
    return kept


def yolo_verdict(buds, case):
    """buds: [(x1,y1,x2,y2)], case: (x1,y1,x2,y2) or None -> (verdict, buds counted)."""
    if case is None:
        return 'NO_CASE', []
    x1, y1, x2, y2 = case
    px, py_ = (x2 - x1) * CASE_PAD, (y2 - y1) * CASE_PAD
    inside = [b for b in buds
              if x1 - px <= (b[0] + b[2]) / 2 <= x2 + px and y1 - py_ <= (b[1] + b[3]) / 2 <= y2 + py_]
    if len(inside) >= 2:
        return 'OK', inside
    if not inside:
        return 'NG_BOTH', inside
    # one bud left: if it sits in the left half, the right one is missing
    return ('NG_R' if (inside[0][0] + inside[0][2]) / 2 < (x1 + x2) / 2 else 'NG_L'), inside


class YoloChecker:
    def __init__(self, path=MODEL_PATH, conf=CONF):
        self.conf = conf
        if not os.path.exists(path):
            raise RuntimeError(f'no model {path} - train first: py tools\\buds_train.py')
        from ultralytics import YOLO
        self.model = YOLO(path)
        names = {v: k for k, v in self.model.names.items()}
        if 'earbud' not in names or 'case' not in names:
            raise RuntimeError(f'model classes {self.model.names} - need earbud and case')
        self.bud_id, self.case_id = names['earbud'], names['case']

    def evaluate(self, frame):
        r = self.model.predict(frame, imgsz=IMGSZ, conf=self.conf, verbose=False)[0]
        buds, cases = [], []
        for (x1, y1, x2, y2), c, p in zip(r.boxes.xyxy.tolist(), r.boxes.cls.tolist(), r.boxes.conf.tolist()):
            box = (int(x1), int(y1), int(x2), int(y2))
            if int(c) == self.bud_id:
                buds.append((p, box))
            elif int(c) == self.case_id:
                cases.append((p, box))
        buds = dedupe(buds)
        case = max(cases)[1] if cases else None
        verdict, inside = yolo_verdict(buds, case)
        return {'verdict': verdict, 'case': case, 'buds': buds, 'inside': inside,
                'why': f'buds in case {len(inside)}/2' if case else 'no case'}


# ---------------------------------------------------------------- rule
def _gain_matched(a, b):
    """Blur both and scale b to a's exposure (camera auto-exposure drifts)."""
    a = cv2.GaussianBlur(a, (5, 5), 0)
    b = cv2.GaussianBlur(b, (5, 5), 0)
    ga, gb = a.mean(axis=2), b.mean(axis=2)
    sel = (gb > 30) & (gb < 225)
    ratio = ga[sel] / gb[sel] if sel.any() else np.array([1.0])
    ratio = ratio[(ratio > 0.5) & (ratio < 2.0)]
    gain = float(np.median(ratio)) if ratio.size else 1.0
    return a, np.clip(b.astype(np.float32) * gain, 0, 255).astype(np.uint8)


def changed_frac(frame, ref, rect):
    x, y, w, h = rect
    a, b = _gain_matched(frame[y:y + h, x:x + w], ref[y:y + h, x:x + w])
    return float((cv2.absdiff(a, b).max(axis=2) > DIFF_T).mean())


class RuleChecker:
    def __init__(self):
        self.cfg = json.load(open(CFG_PATH)) if os.path.exists(CFG_PATH) else {'slots': {}}
        self.ref = cv2.imread(REF_PATH) if os.path.exists(REF_PATH) else None
        self.empty = cv2.imread(EMPTY_PATH) if os.path.exists(EMPTY_PATH) else None

    def ready(self, frame):
        s = self.cfg['slots']
        return 'L' in s and 'R' in s and self.ref is not None and self.ref.shape == frame.shape

    def save(self):
        json.dump(self.cfg, open(CFG_PATH, 'w'), indent=1)

    def evaluate(self, frame):
        res = {'verdict': None, 'scores': {}, 'why': 'setup: l/r + drag slots, s = reference'}
        if not self.ready(frame):
            return res
        slots = self.cfg['slots']
        if self.empty is not None and self.empty.shape == frame.shape:
            # case present? the slot area must look more like the reference than like the empty table
            xs = [v for r in slots.values() for v in (r[0], r[0] + r[2])]
            ys = [v for r in slots.values() for v in (r[1], r[1] + r[3])]
            box = (min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys))
            if changed_frac(frame, self.empty, box) < changed_frac(frame, self.ref, box):
                res.update(verdict='NO_CASE', why='looks like empty table')
                return res
        sc = {k: changed_frac(frame, self.ref, r) for k, r in slots.items()}
        miss = [k for k in 'LR' if sc[k] > MISS_FRAC]
        res['scores'] = sc
        res['verdict'] = 'OK' if not miss else ('NG_BOTH' if len(miss) == 2 else 'NG_' + miss[0])
        res['why'] = f'changed L{sc["L"]:.0%} R{sc["R"]:.0%} (miss >{MISS_FRAC:.0%})'
        return res


# ---------------------------------------------------------------- display
def _up(v):
    return int(v * SCALE)


def draw(frame, res, shown, title, rule_cfg=None, drag=None):
    out = cv2.resize(frame, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
    if rule_cfg is not None:
        for k, (x, y, w, h) in rule_cfg['slots'].items():
            sc = res.get('scores', {}).get(k)
            c = (200, 200, 200) if sc is None else ((0, 0, 255) if sc > MISS_FRAC else (0, 200, 0))
            cv2.rectangle(out, (_up(x), _up(y)), (_up(x + w), _up(y + h)), c, 2)
            cv2.putText(out, k, (_up(x) + 3, _up(y) + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
        if drag:
            (x0, y0), (x1, y1) = drag
            cv2.rectangle(out, (_up(x0), _up(y0)), (_up(x1), _up(y1)), (0, 255, 255), 1)
    if res.get('case'):
        x1, y1, x2, y2 = res['case']
        cv2.rectangle(out, (_up(x1), _up(y1)), (_up(x2), _up(y2)), (255, 120, 0), 2)
    for b in res.get('buds', []):
        c = (0, 200, 0) if b in res.get('inside', []) else (150, 150, 150)
        cv2.rectangle(out, (_up(b[0]), _up(b[1])), (_up(b[2]), _up(b[3])), c, 2)
    cv2.putText(out, f'{title}: {shown or "..."}', (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                COL.get(shown, (200, 200, 200)), 2)
    cv2.putText(out, res.get('why', ''), (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return out


# ---------------------------------------------------------------- eval / selftest
def read_list(src):
    if src.endswith('.txt'):
        return [ln.strip() for ln in open(src) if ln.strip()]
    return [os.path.join(src, f) for f in sorted(os.listdir(src)) if f.lower().endswith(('.jpg', '.png'))]


def run_eval(src, checkers):
    files = [(p, TRUTH.get(os.path.basename(p).split('_')[0])) for p in read_list(src)]
    files = [(p, t) for p, t in files if t]
    print(f'{len(files)} labelled photos from {src}')
    for name, chk in checkers.items():
        conf, wrong = Counter(), []
        for p, truth in files:
            v = chk.evaluate(cv2.imread(p))['verdict']
            conf[truth, v] += 1
            if v != truth:
                wrong.append(f'  {os.path.basename(p)}: {v}')
        ok = sum(n for (t, v), n in conf.items() if t == v)
        print(f'\n[{name}] accuracy {ok}/{len(files)} = {ok / max(1, len(files)):.1%}')
        keys = list(TRUTH.values())
        print('  truth \\ pred ' + ' '.join(f'{k:>8s}' for k in keys + ['None']))
        for t in keys:
            print(f'  {t:12s} ' + ' '.join(f'{conf[t, k]:8d}' for k in keys + [None]))
        print('\n'.join(wrong[:20]))


def selftest():
    ok = True

    def scene(left, right, case=True):
        img = np.full((240, 320, 3), (90, 110, 120), np.uint8)
        if case:
            cv2.rectangle(img, (90, 70), (230, 170), (40, 40, 40), -1)
            for cx, there in ((130, left), (190, right)):
                cv2.ellipse(img, (cx, 120), (18, 30), 0, 0, 360, (235, 235, 235) if there else (10, 10, 10), -1)
        return img

    rc = RuleChecker.__new__(RuleChecker)
    rc.cfg = {'slots': {'L': [108, 86, 44, 68], 'R': [168, 86, 44, 68]}}
    rc.ref, rc.empty = scene(1, 1), scene(0, 0, case=False)
    for args, want in (((1, 1), 'OK'), ((0, 1), 'NG_L'), ((1, 0), 'NG_R'), ((0, 0), 'NG_BOTH'),
                       ((0, 0, False), 'NO_CASE')):
        v = rc.evaluate(scene(*args))['verdict']
        ok &= v == want
        print(f'rule {str(args):14s} -> {v:8s} {"ok" if v == want else "MISMATCH"}')
    d = dedupe([(0.96, (211, 68, 246, 129)), (0.42, (211, 69, 246, 129)), (0.9, (150, 68, 185, 129))])
    ok &= len(d) == 2
    print(f'dedupe 3 boxes (2 overlap) -> {len(d)}  {"ok" if len(d) == 2 else "MISMATCH"}')
    case = (90, 70, 230, 170)
    for buds, cs, want in (([(112, 90, 148, 150), (172, 90, 208, 150)], case, 'OK'),
                           ([(172, 90, 208, 150)], case, 'NG_L'),
                           ([(112, 90, 148, 150), (10, 10, 40, 60)], case, 'NG_R'),   # 2nd bud lies outside
                           ([], case, 'NG_BOTH'), ([(112, 90, 148, 150)], None, 'NO_CASE')):
        v = yolo_verdict(buds, cs)[0]
        ok &= v == want
        print(f'yolo {len(buds)} buds case={cs is not None!s:5s} -> {v:8s} {"ok" if v == want else "MISMATCH"}')
    return 0 if ok else 1


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='http://192.168.5.1:81/stream')
    ap.add_argument('--port', default='COM9')
    ap.add_argument('--mode', choices=['both', 'yolo', 'rule'], default='both')
    ap.add_argument('--lamp', choices=['yolo', 'rule'], default=None, help='which method drives the lamp')
    ap.add_argument('--model', default=MODEL_PATH)
    ap.add_argument('--conf', type=float, default=CONF, help='yolo box confidence threshold')
    ap.add_argument('--no-robot', action='store_true')
    ap.add_argument('--eval', metavar='DIR_OR_TXT')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    checkers = {}
    if args.mode in ('both', 'rule'):
        checkers['rule'] = RuleChecker()
    if args.mode in ('both', 'yolo'):
        checkers['yolo'] = YoloChecker(args.model, args.conf)
    if args.eval:
        run_eval(args.eval, checkers)
        return 0
    lamp_by = args.lamp or ('yolo' if 'yolo' in checkers else 'rule')
    if lamp_by not in checkers:
        ap.error(f'--lamp {lamp_by} needs --mode both or {lamp_by}')
    rule = checkers.get('rule')

    stabs = {k: Stabilizer(STABLE_S) for k in checkers}
    ui = {'arm': None, 'start': None, 'drag': None}

    def on_mouse(ev, x, y, *_):
        if rule is None or ui['arm'] is None or x >= 320 * SCALE:   # rule panel is the left one
            return
        x, y = min(x // SCALE, 319), min(y // SCALE, 239)
        if ev == cv2.EVENT_LBUTTONDOWN:
            ui['start'] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and ui['start']:
            ui['drag'] = (ui['start'], (x, y))
        elif ev == cv2.EVENT_LBUTTONUP and ui['start']:
            (x0, y0) = ui['start']
            if abs(x - x0) > 4 and abs(y - y0) > 4:
                rule.cfg['slots'][ui['arm']] = [min(x0, x), min(y0, y), abs(x - x0), abs(y - y0)]
                rule.save()
                print('slot', ui['arm'], rule.cfg['slots'][ui['arm']], '-> now press s with both buds in')
            ui.update(arm=None, start=None, drag=None)

    robot = close = None
    frozen = None
    camera_ok = True
    try:
        if not args.no_robot:
            from line_follow_pc_v2 import Robot
            robot = Robot(args.port)
            robot.start(init=False)          # lamp only, robot does not stand up / move
            robot.send('B')
            print('Robot lamp ready (blue = idle).')
        get_frame, close = open_source(args.source, print)
        cv2.namedWindow('buds check')
        cv2.setMouseCallback('buds check', on_mouse)
        snap_dir = os.path.join(HERE, 'logs', time.strftime('buds_%Y%m%d_%H%M%S'))
        os.makedirs(snap_dir, exist_ok=True)
        last_snap = 0.0
        print('lamp follows', lamp_by)
        while True:
            frame, age = (frozen, 0.0) if frozen is not None else get_frame()
            if robot:
                robot.poll()
            if age > STALE_S:
                if camera_ok:
                    camera_ok = False
                    print(time.strftime('%H:%M:%S'), 'NO CAMERA')
                    stabs = {k: Stabilizer(STABLE_S) for k in checkers}
                    if robot:
                        robot.send('B')
                if cv2.waitKey(30) & 0xFF in (ord('q'), 27):
                    break
                continue
            camera_ok = True
            panels = []
            for name, chk in checkers.items():
                res = chk.evaluate(frame)
                st = stabs[name]
                if res['verdict'] and st.update(res['verdict'], time.monotonic()):
                    print(time.strftime('%H:%M:%S'), f'{name:4s}', st.value, res['why'])
                    if robot and name == lamp_by:
                        robot.send(LAMP[st.value])
                panels.append(draw(frame, res, st.value, name + (' *' if name == lamp_by else ''),
                                   rule.cfg if chk is rule else None, ui['drag'] if chk is rule else None))
            shown = np.hstack(panels)
            if ui['arm']:
                cv2.putText(shown, f'drag the {ui["arm"]} slot', (8, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (0, 255, 255), 2)
            cv2.imshow('buds check', shown)
            if time.monotonic() - last_snap > 2:
                last_snap = time.monotonic()
                cv2.imwrite(os.path.join(snap_dir, time.strftime('%H%M%S_view.jpg')), shown)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord('q'), 27):
                break
            if k == ord('f'):
                frozen = None if frozen is not None else frame.copy()
            if rule is not None:
                if k in (ord('l'), ord('r')):
                    ui['arm'] = chr(k).upper()
                elif k == ord('s'):
                    rule.ref = frame.copy()
                    cv2.imwrite(REF_PATH, rule.ref)
                    print(time.strftime('%H:%M:%S'), 'reference saved (both buds in)', REF_PATH)
                    stabs['rule'] = Stabilizer(STABLE_S)
                elif k == ord('e'):
                    rule.empty = frame.copy()
                    cv2.imwrite(EMPTY_PATH, rule.empty)
                    print(time.strftime('%H:%M:%S'), 'empty table saved', EMPTY_PATH)
    finally:
        if robot:
            robot.send('B')
            time.sleep(0.1)
            robot.close()
        if close:
            close()
        cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
