#!/usr/bin/env python3
"""Train the 4-keypoint tray pose model off the labelled sweep.

The dataset is built by ``auto_label_keypoints.py``; the weights are written
outside the repository (``/opt/jcheng/models`` by default in the runbook).
Horizontal flip is disabled: it would mirror the corner order, and the tray's
keypoint identity must stay fixed across augmentations. Vertical flip and
90-degree rotation are left to the default mosaic/affine augmentation, which
keeps the rectangle a rectangle.

Example:
    python3 scripts/train_tray_pose.py \
      --data ~/datasets/tray_pose_20261202/data.yaml \
      --out /opt/jcheng/models/tray_pose_20261202 --epochs 150
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', required=True)
    parser.add_argument('--model', default='yolo11n-pose.pt')
    parser.add_argument('--out', required=True,
                        help='run directory outside the repository')
    parser.add_argument('--name', default='tray_pose_v1')
    parser.add_argument('--epochs', type=int, default=150)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--batch', type=int, default=8)
    parser.add_argument('--patience', type=int, default=40)
    parser.add_argument('--device', default='0')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args(argv)

    repo = os.path.abspath(ROOT)
    target = os.path.abspath(args.out)
    if os.path.commonpath([repo, target]) == repo:
        raise SystemExit('refusing to write model weights inside the repo: '
                         '{}'.format(target))
    data_path = os.path.abspath(args.data)
    if not os.path.exists(data_path):
        raise SystemExit('dataset descriptor not found: {}'.format(data_path))
    os.makedirs(target, exist_ok=True)
    # A bare model name makes Ultralytics download into the current directory;
    # run from the output directory so no .pt lands in the repository.
    if os.path.dirname(args.model) == '':
        os.chdir(target)
    model_path = args.model

    try:
        from ultralytics import YOLO
    except ImportError as error:
        raise SystemExit(
            'ultralytics is not installed; run in the GPU venv '
            '({})'.format(error))
    model = YOLO(model_path)
    model.train(
        data=data_path,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        workers=args.workers,
        patience=args.patience,
        seed=args.seed,
        project=target,
        name=args.name,
        exist_ok=True,
        # A horizontal flip mirrors the corner order; keep keypoint identity
        # stable and let rotation/scale/mosaic provide the variety.
        fliplr=0.0,
        flipud=0.0,
        degrees=10.0,
        translate=0.1,
        scale=0.5,
        mosaic=1.0,
        plots=True,
        verbose=True,
    )
    run_dir = os.path.join(target, args.name)
    best = os.path.join(run_dir, 'weights', 'best.pt')
    last = os.path.join(run_dir, 'weights', 'last.pt')
    stable = os.path.join(target, 'best.pt')
    if os.path.exists(best):
        shutil.copyfile(best, stable)
    elif os.path.exists(last):
        shutil.copyfile(last, stable)
    else:
        raise SystemExit('training finished without weights in {}'.format(
            run_dir))
    summary = {
        'model': args.model,
        'data': data_path,
        'run': run_dir,
        'best': stable,
        'epochs': args.epochs,
        'imgsz': args.imgsz,
        'batch': args.batch,
        'seed': args.seed,
        'fliplr': 0.0,
    }
    with open(os.path.join(target, 'training.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(summary, handle, indent=2, sort_keys=True)
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == '__main__':
    sys.exit(main())
