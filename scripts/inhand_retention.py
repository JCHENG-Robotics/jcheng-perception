#!/usr/bin/env python3
"""In-hand retention from an ArUco tag on the object (offline image sequence).

This is an **acquisition helper**, not a general object detector. It reads a
sequence of images, finds a 4x4 ArUco tag, converts the tag centre to metres
with a caller-supplied ``--px-per-mm`` scale and feeds the resulting feature
window to the pure ``jcheng_perception_core.retention`` observer.

The tag tool is useful when the object carries a visible tag (the 2026-12-05
tray work used this idea). It does not prove that an untagged object is held,
and a missing tag is reported as ``occluded``, not as ``not held``. No camera,
robot, DDS or motion path is opened.

    python3 scripts/inhand_retention.py \
        --images frame_*.png --tag-id 7 --px-per-mm 2.65 --json

Synthetic images are for logic tests only; a real slip accuracy needs a
supervised capture with independent labels.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / 'ros2_ws' / 'src' / 'jcheng_perception_core'
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))

from jcheng_perception_core.retention import (  # noqa: E402
    RetentionConfig,
    RetentionFrame,
    observe,
)

DICTIONARY = cv2.aruco.DICT_4X4_50


def detect_marker(image_path, tag_id):
    """Return the tag centre in pixels, or a not-found record."""

    image = cv2.imread(str(image_path))
    if image is None:
        return {'found': False, 'error': f'cannot read {image_path}'}
    if not hasattr(cv2.aruco, 'detectMarkers'):
        return {
            'found': False,
            'error': 'cv2.aruco.detectMarkers is unavailable; install opencv-contrib',
        }
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
    if ids is None:
        return {'found': False, 'error': 'no tag'}
    for index, marker_id in enumerate(ids.ravel().tolist()):
        if marker_id != tag_id:
            continue
        points = corners[index][0].astype(float)
        return {
            'found': True,
            'tag_id': marker_id,
            'centre_px': [float(points[:, 0].mean()), float(points[:, 1].mean())],
            'corners_px': points.tolist(),
        }
    return {'found': False, 'error': f'tag {tag_id} not found'}


def frames_from_images(
    paths,
    tag_id,
    px_per_mm,
    interval_s=0.1,
    object_id='tagged_object',
    source='aruco_tag',
    reference_centre=None,
):
    """Turn an ordered image list into retention frames and a reference centre."""

    if px_per_mm <= 0.0:
        raise ValueError('px_per_mm must be positive')
    if interval_s <= 0.0:
        raise ValueError('interval_s must be positive')
    frames = []
    reference = reference_centre
    for index, path in enumerate(paths):
        detection = detect_marker(path, tag_id)
        if detection['found'] and reference is None:
            reference = detection['centre_px']
        present = True if detection['found'] else None
        shift_m = None
        if detection['found'] and reference is not None:
            dx = detection['centre_px'][0] - reference[0]
            dy = detection['centre_px'][1] - reference[1]
            shift_m = math.hypot(dx, dy) / (px_per_mm * 1000.0)
        frames.append(
            RetentionFrame(
                frame_id=index,
                stamp_s=index * interval_s,
                object_id=object_id,
                object_present=present,
                object_confidence=1.0 if detection['found'] else None,
                shift_m=shift_m,
                gripper_closed=None,
                occluded=not detection['found'],
                valid=True,
                source=source,
            )
        )
    return tuple(frames), reference


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--images', nargs='+', help='image paths in time order')
    parser.add_argument('--dir', help='directory of images, sorted by name')
    parser.add_argument('--tag-id', type=int, default=7)
    parser.add_argument('--px-per-mm', type=float, required=True, help='caller calibration; no default')
    parser.add_argument('--interval-s', type=float, default=0.1)
    parser.add_argument('--max-window-s', type=float, default=5.0)
    parser.add_argument('--min-positive', type=int, default=3)
    parser.add_argument('--absent-confirm', type=int, default=3)
    parser.add_argument('--slip-threshold-mm', type=float, default=3.0)
    parser.add_argument('--object-id', default='tagged_object')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    if args.images:
        paths = [Path(item) for item in args.images]
    elif args.dir:
        directory = Path(args.dir)
        paths = sorted(
            path
            for path in directory.iterdir()
            if path.suffix.lower() in {'.png', '.jpg', '.jpeg', '.bmp'}
        )
    else:
        parser.error('give --images or --dir')
    if not paths:
        parser.error('no images found')

    frames, reference = frames_from_images(
        paths,
        args.tag_id,
        args.px_per_mm,
        interval_s=args.interval_s,
        object_id=args.object_id,
    )
    config = RetentionConfig(
        max_window_s=args.max_window_s,
        min_positive_frames=args.min_positive,
        absent_confirm_frames=args.absent_confirm,
        slip_threshold_m=args.slip_threshold_mm / 1000.0,
    )
    result = observe(frames, config)
    payload = {
        'state': result.state,
        'reason': result.reason,
        'positive_frames': result.positive_frames,
        'absent_frames': result.absent_frames,
        'occluded_frames': result.occluded_frames,
        'shift_m': result.shift_m,
        'slip_assessed': result.slip_assessed,
        'object_id': result.object_id,
        'window_start_s': result.window_start_s,
        'window_end_s': result.window_end_s,
        'source': result.source,
        'limitations': list(result.limitations),
        'reference_centre_px': reference,
        'frames': len(frames),
        'note': (
            'ArUco-tag acquisition; a missing tag is occlusion, not absence. '
            'This is not a general object-retention or slip-accuracy claim.'
        ),
    }
    if args.json:
        print(json.dumps(payload, indent=1, sort_keys=True))
    else:
        print(f'state: {result.state}')
        print(f'reason: {result.reason}')
        print(f'frames: {len(frames)} positive={result.positive_frames} absent={result.absent_frames} occluded={result.occluded_frames}')
        print(f'shift_m: {result.shift_m} slip_assessed={result.slip_assessed}')
        for limitation in result.limitations:
            print(f'limitation: {limitation}')
    if result.state == 'INVALID':
        return 2
    return 0 if result.state == 'HELD' else 1


if __name__ == '__main__':
    sys.exit(main())
