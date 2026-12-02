#!/usr/bin/env python3
"""Build a square ROI-crop pose dataset from the full-frame keypoint labels.

The 640 full-frame model is limited by the tray's pixel size (about 100 x 70
px in the sweep and 55 x 40 px in the session frames). Each crop is a square
of ``scale * max(tray box side)`` source pixels, clamped, shifted inside the
frame, and resized to ``size`` x ``size``; the tray then spans a similar
fraction of every training image. The crop window is produced by the same
``crop_window`` helper the inference path uses, so the coordinates agree.

Example:
    python3 scripts/build_pose_crops.py \
      --labels ~/datasets/tray_pose_20261202/labels.jsonl \
      --out ~/datasets/tray_pose_crop_20261202
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.track_eval import (  # noqa: E402
    crop_side_for,
    crop_window,
    map_to_crop,
)


def sha256(path):
    """Return a file's SHA-256."""
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def read_labels(path):
    """Yield the raw label records, keeping ``corners_raw_px``."""
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield json.loads(line)


def crop_record(record, scale, min_side, max_side, size):
    """Return ``(crop, label_line, crop_map)`` for one label record.

    ``record`` is one ``labels.jsonl`` line; the image is read here.
    """
    import cv2

    image = cv2.imread(record['image'])
    if image is None:
        raise SystemExit('cannot read image: {}'.format(record['image']))
    pixels = np.asarray(record['corners_raw_px'], dtype=np.float64)
    if pixels.shape != (4, 2):
        raise SystemExit('bad corners_raw_px for {}'.format(record['name']))
    left = float(pixels[:, 0].min())
    right = float(pixels[:, 0].max())
    top = float(pixels[:, 1].min())
    bottom = float(pixels[:, 1].max())
    side = crop_side_for(right - left, bottom - top, scale=scale,
                         min_side_px=min_side, max_side_px=max_side)
    window = crop_window(((left + right) / 2.0, (top + bottom) / 2.0), side,
                         image.shape)
    x0, y0, side = window
    crop = image[y0:y0 + side, x0:x0 + side]
    if crop.shape[0] != side or crop.shape[1] != side:
        raise SystemExit('crop window is not square for {}'.format(
            record['name']))
    crop = cv2.resize(crop, (size, size), interpolation=cv2.INTER_CUBIC)
    local = map_to_crop(pixels, window) / float(side)
    visible = record.get('visible') or [True, True, True, True]
    bbox_x0, bbox_y0 = local.min(axis=0)
    bbox_x1, bbox_y1 = local.max(axis=0)
    fields = ['0',
              '{:.6f}'.format((bbox_x0 + bbox_x1) / 2.0),
              '{:.6f}'.format((bbox_y0 + bbox_y1) / 2.0),
              '{:.6f}'.format(bbox_x1 - bbox_x0),
              '{:.6f}'.format(bbox_y1 - bbox_y0)]
    for (u, v), flag in zip(local, visible):
        fields.extend(['{:.6f}'.format(u), '{:.6f}'.format(v),
                       '2' if flag else '0'])
    crop_map = {
        'name': record['name'],
        'split': record['split'],
        'x0': int(x0),
        'y0': int(y0),
        'side': int(side),
        'size': int(size),
    }
    return crop, ' '.join(fields), crop_map


def write_dataset_yaml(out):
    """Write the Ultralytics pose descriptor for the crop dataset."""
    with open(os.path.join(out, 'data.yaml'), 'w', encoding='utf-8') as handle:
        handle.write('path: {}\n'.format(os.path.abspath(out)))
        handle.write('train: images/train\n')
        handle.write('val: images/val\n')
        handle.write('test: images/test\n')
        handle.write('names:\n  0: tray\n')
        handle.write('kpt_shape: [4, 3]\n')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labels', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--scale', type=float, default=2.5)
    parser.add_argument('--min-side', type=int, default=96)
    parser.add_argument('--max-side', type=int, default=320)
    parser.add_argument('--size', type=int, default=640)
    args = parser.parse_args(argv)
    if args.scale <= 0.0 or args.min_side < 1 or args.max_side < args.min_side:
        raise SystemExit('invalid crop scale bounds')
    if args.size < 64:
        raise SystemExit('crop size is too small')
    import cv2

    os.makedirs(args.out, exist_ok=True)
    counts = {'train': 0, 'val': 0, 'test': 0}
    maps_path = os.path.join(args.out, 'crop_map.jsonl')
    with open(maps_path, 'w', encoding='utf-8') as maps:
        for record in read_labels(args.labels):
            split = record.get('split', 'train')
            crop, line, crop_map = crop_record(
                record, args.scale, args.min_side, args.max_side, args.size)
            image_dir = os.path.join(args.out, 'images', split)
            label_dir = os.path.join(args.out, 'labels', split)
            os.makedirs(image_dir, exist_ok=True)
            os.makedirs(label_dir, exist_ok=True)
            cv2.imwrite(os.path.join(
                image_dir, record['name'] + '.png'), crop)
            with open(os.path.join(
                    label_dir, record['name'] + '.txt'), 'w',
                    encoding='utf-8') as handle:
                handle.write(line + '\n')
            maps.write(json.dumps(crop_map, sort_keys=True) + '\n')
            counts[split] = counts.get(split, 0) + 1
    write_dataset_yaml(args.out)
    manifest = {
        'created': '2026-12-02',
        'labels': os.path.basename(args.labels),
        'labels_sha256': sha256(args.labels),
        'crop': {'scale': args.scale, 'min_side': args.min_side,
                 'max_side': args.max_side, 'size': args.size},
        'counts': counts,
        'crop_map_sha256': sha256(maps_path),
        'note': ('The tray bbox comes from the reference label corners, not '
                 'from a detector; at inference the box is the first-pass '
                 'full-frame pose model.'),
    }
    with open(os.path.join(args.out, 'manifest.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(manifest, handle, indent=2, sort_keys=True)
    print(json.dumps(manifest, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
