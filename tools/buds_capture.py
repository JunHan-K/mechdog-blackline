"""Collect training photos for buds_check.py from the SAME camera used for inspection.

    py tools\\buds_capture.py                 # ESP32-S3 stream (joins camera Wi-Fi once)
    py tools\\buds_capture.py --source 0      # webcam

Pick the state of the case on the table, then save:
  1 ok (both buds in)   2 missL (left missing)   3 missR (right missing)   4 empty (case, no buds)
  5 nocase (no case, maybe loose buds lying around)
  SPACE  save one photo          a  auto-save every 0.5 s on/off (move / rotate the case while it runs)
  q/ESC  quit
Photos -> dataset/images/<state>_<time>.jpg. The prefix is the ground truth used by
`py buds_check.py --eval`. Aim for >= 50 per state, varied position / angle / light."""
import argparse
import os
import sys
import time
from collections import Counter

import cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from vest_check import open_source, SCALE, STALE_S  # noqa: E402

OUT = os.path.join(ROOT, 'dataset', 'images')
STATES = {ord('1'): 'ok', ord('2'): 'missL', ord('3'): 'missR', ord('4'): 'empty', ord('5'): 'nocase'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='http://192.168.5.1:81/stream')
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    count = Counter(f.split('_')[0] for f in os.listdir(OUT) if f.endswith('.jpg'))
    state, auto, last = 'ok', False, 0.0
    get_frame, close = open_source(args.source, print)
    try:
        while True:
            frame, age = get_frame()
            k = cv2.waitKey(30) & 0xFF
            if k in (ord('q'), 27):
                break
            if age > STALE_S:
                continue
            if k in STATES:
                state = STATES[k]
            if k == ord('a'):
                auto = not auto
            if k == ord(' ') or (auto and time.monotonic() - last > 0.5):
                last = time.monotonic()
                name = f'{state}_{time.strftime("%Y%m%d_%H%M%S")}_{int(time.time() * 1000) % 1000:03d}.jpg'
                cv2.imwrite(os.path.join(OUT, name), frame)
                count[state] += 1
            out = cv2.resize(frame, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST)
            cv2.putText(out, f'state: {state}{"  AUTO" if auto else ""}', (8, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 0, 255) if auto else (0, 255, 255), 2)
            cv2.putText(out, '  '.join(f'{s}:{count[s]}' for s in STATES.values()), (8, out.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.imshow('buds capture', out)
    finally:
        close()
        cv2.destroyAllWindows()
    print('saved so far:', dict(count))
    return 0


if __name__ == '__main__':
    sys.exit(main())
