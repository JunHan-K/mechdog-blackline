"""Train the earbud / case detector for buds_check.py on the local GPU (or CPU).

    py tools\\buds_train.py                  # split + train yolo26n, copy best weights to models/buds.pt
    py tools\\buds_train.py --epochs 150 --model yolo11n.pt

Needs internet ONCE to download the pretrained weights (not while on the camera Wi-Fi).
Uses only photos that have a label file (tools\\buds_label.py). Split 80/20 per state (file prefix),
fixed seed -> dataset/train.txt, dataset/val.txt, dataset/buds.yaml.
Afterwards check the verdict accuracy on photos the model never saw:
    py buds_check.py --eval dataset\\val.txt"""
import argparse
import os
import random
import shutil
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DS = os.path.join(ROOT, 'dataset')
NAMES = ['earbud', 'case']


def split(val_frac, seed):
    groups = defaultdict(list)
    for f in sorted(os.listdir(os.path.join(DS, 'images'))):
        if os.path.exists(os.path.join(DS, 'labels', os.path.splitext(f)[0] + '.txt')):
            groups[f.split('_')[0]].append(os.path.join(DS, 'images', f))
    rnd = random.Random(seed)
    train, val = [], []
    for state, files in sorted(groups.items()):
        rnd.shuffle(files)
        n = max(1, round(len(files) * val_frac)) if len(files) > 1 else 0
        val += files[:n]
        train += files[n:]
        print(f'  {state:7s} train {len(files) - n:4d}  val {n:4d}')
    for name, lst in (('train', train), ('val', val)):
        with open(os.path.join(DS, name + '.txt'), 'w') as fh:
            fh.write('\n'.join(lst) + '\n')
    yaml = os.path.join(DS, 'buds.yaml')
    with open(yaml, 'w') as fh:
        fh.write(f'path: {DS}\ntrain: train.txt\nval: val.txt\nnames:\n'
                 + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    return yaml, len(train), len(val)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='yolo26n.pt')
    ap.add_argument('--epochs', type=int, default=100)
    ap.add_argument('--imgsz', type=int, default=320)
    ap.add_argument('--val', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    yaml, nt, nv = split(args.val, args.seed)
    if nt < 20 or nv < 5:
        print(f'only {nt} train / {nv} val labelled photos - label more first (tools\\buds_label.py)')
        return 1
    import torch
    from ultralytics import YOLO
    device = 0 if torch.cuda.is_available() else 'cpu'
    print('device:', torch.cuda.get_device_name(0) if device == 0 else 'CPU (slow but works for nano)')
    model = YOLO(args.model)
    # camera view is fixed and top-down: no vertical flips; left/right flips are fine
    # (the detector only finds buds; which side is missing is decided from positions afterwards)
    r = model.train(data=yaml, epochs=args.epochs, imgsz=args.imgsz, batch=16, device=device, workers=2,
                    project=os.path.join(ROOT, 'runs'), name='buds', exist_ok=True, patience=30,
                    fliplr=0.5, flipud=0.0, degrees=15, hsv_v=0.5, mosaic=1.0, seed=args.seed)
    best = os.path.join(str(r.save_dir), 'weights', 'best.pt')
    os.makedirs(os.path.join(ROOT, 'models'), exist_ok=True)
    shutil.copy(best, os.path.join(ROOT, 'models', 'buds.pt'))
    print('model ->', os.path.join(ROOT, 'models', 'buds.pt'))
    print('next:  py buds_check.py --eval dataset\\val.txt')
    return 0


if __name__ == '__main__':
    sys.exit(main())
