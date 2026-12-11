"""Minimal offline box labeller (YOLO format) for the buds photos. No internet needed.

    py tools\\buds_label.py            # starts at the first photo without a label file

  drag (left mouse)  new box of the current class     right click in a box  delete it
  1 earbud   2 case  current class                   z  undo last box
  c  copy the previous photo's boxes (burst photos where nothing moved), then fix them
  SPACE / n  save + next     p  save + previous     x  reject photo (moved to dataset/rejected)
  q/ESC  save + quit
Rules: box EVERY visible earbud (also loose ones outside the case) and the case (whole case, lid excluded).
A photo with nothing to box still gets saved (empty label file = negative example).
Labels -> dataset/labels/<photo>.txt   (class cx cy w h, normalised)."""
import os
import shutil
import sys

import cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IMG = os.path.join(ROOT, 'dataset', 'images')
LBL = os.path.join(ROOT, 'dataset', 'labels')
REJ = os.path.join(ROOT, 'dataset', 'rejected')
NAMES = ['earbud', 'case']
COLS = [(0, 220, 0), (255, 120, 0)]


def lbl_path(f):
    return os.path.join(LBL, os.path.splitext(f)[0] + '.txt')


def load(f, w, h):
    p = lbl_path(f)
    if not os.path.exists(p):
        return None
    boxes = []
    for ln in open(p):
        c, cx, cy, bw, bh = ln.split()
        cx, cy, bw, bh = float(cx) * w, float(cy) * h, float(bw) * w, float(bh) * h
        boxes.append([int(c), cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2])
    return boxes


def save(f, boxes, w, h):
    with open(lbl_path(f), 'w') as fh:
        for c, x1, y1, x2, y2 in boxes:
            fh.write(f'{c} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}\n')


def main():
    os.makedirs(LBL, exist_ok=True)
    files = sorted(f for f in os.listdir(IMG) if f.lower().endswith(('.jpg', '.png'))) if os.path.isdir(IMG) else []
    if not files:
        print('no photos in', IMG, '- run tools\\buds_capture.py first')
        return 1
    i = next((n for n, f in enumerate(files) if not os.path.exists(lbl_path(f))), 0)
    st = {'cls': 0, 'start': None, 'cur': None, 'boxes': [], 'prev': []}
    scale = 1.0

    def on_mouse(ev, x, y, *_):
        x, y = x / scale, y / scale
        if ev == cv2.EVENT_LBUTTONDOWN:
            st['start'] = (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and st['start']:
            st['cur'] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and st['start']:
            (x0, y0) = st['start']
            if abs(x - x0) > 3 and abs(y - y0) > 3:
                st['boxes'].append([st['cls'], min(x0, x), min(y0, y), max(x0, x), max(y0, y)])
            st['start'] = st['cur'] = None
        elif ev == cv2.EVENT_RBUTTONDOWN:
            hit = [b for b in st['boxes'] if b[1] <= x <= b[3] and b[2] <= y <= b[4]]
            if hit:   # smallest box under the cursor (a bud inside the case box)
                st['boxes'].remove(min(hit, key=lambda b: (b[3] - b[1]) * (b[4] - b[2])))

    cv2.namedWindow('buds label')
    cv2.setMouseCallback('buds label', on_mouse)
    while 0 <= i < len(files):
        f = files[i]
        img = cv2.imread(os.path.join(IMG, f))
        h, w = img.shape[:2]
        scale = max(1.0, 640 / w) if w <= 640 else 640 / w
        loaded = load(f, w, h)
        st['boxes'] = loaded if loaded is not None else []
        step = 0
        while not step:
            out = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
            for c, x1, y1, x2, y2 in st['boxes']:
                cv2.rectangle(out, (int(x1 * scale), int(y1 * scale)), (int(x2 * scale), int(y2 * scale)), COLS[c], 2)
            if st['start'] and st['cur']:
                (x0, y0), (x1, y1) = st['start'], st['cur']
                cv2.rectangle(out, (int(x0 * scale), int(y0 * scale)), (int(x1 * scale), int(y1 * scale)),
                              COLS[st['cls']], 1)
            cv2.putText(out, f'[{i + 1}/{len(files)}] {f}', (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            cv2.putText(out, f'class: {NAMES[st["cls"]]}  boxes: {len(st["boxes"])}'
                        + ('' if loaded is None else '  (labelled)'), (6, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        COLS[st['cls']], 2)
            cv2.imshow('buds label', out)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord('1'), ord('2')):
                st['cls'] = k - ord('1')
            elif k == ord('z') and st['boxes']:
                st['boxes'].pop()
            elif k == ord('c'):
                st['boxes'] = [b[:] for b in st['prev']]
            elif k in (ord(' '), ord('n')):
                step = 1
            elif k == ord('p'):
                step = -1
            elif k in (ord('q'), 27):
                step = 99
            elif k == ord('x'):
                os.makedirs(REJ, exist_ok=True)
                shutil.move(os.path.join(IMG, f), os.path.join(REJ, f))
                if os.path.exists(lbl_path(f)):
                    os.remove(lbl_path(f))
                files.pop(i)
                step = 'rejected'
        if step == 'rejected':
            continue
        save(f, st['boxes'], w, h)
        st['prev'] = [b[:] for b in st['boxes']]
        if step == 99:
            break
        i = max(0, i + step) if step < 0 else i + step
    cv2.destroyAllWindows()
    done = sum(os.path.exists(lbl_path(g)) for g in files)
    print(f'labelled {done}/{len(files)} photos -> {LBL}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
