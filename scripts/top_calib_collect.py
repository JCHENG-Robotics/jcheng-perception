#!/usr/bin/env python3
"""One calibration sample: raw top-camera pose plus its measured truth.

This is the collection half of ``top_calib_multipoint.py``. It runs the
**raw** detector (no registered ``view_bias``) on one already-captured top
frame and appends the pair to a sample manifest:

* ``seed_m`` is the raw pose the detector settled on, so a re-run of the
  manifest scans around the same place;
* ``truth_m`` is what you pass on the command line, measured independently;
* ``truth_source`` records where the truth came from (see
  ``docs/TOP_CALIB_MULTIPOINT.md``).

Capture is deliberately not done here: the top colour stream must come from
the Orbbec SDK on the cell host (``scripts/depth_capture.py --serial ...``),
and keeping the network out of this tool keeps it testable and read-only.

Typical use, one call per tray position::

    # tray seated in the known slot; truth is the wrist-derived slot pose
    python3 scripts/top_calib_collect.py --samples evidence/<run>/samples.yaml \
      --id slot --image evidence/<run>/top_slot.png \
      --grid-mm 16 --truth 0.19908 0.00044 --truth-yaw-deg 0.97 \
      --truth-source seated_slot --note "tray seated in the slot"

    # elsewhere, after a touch-point measurement
    python3 scripts/top_calib_collect.py --samples evidence/<run>/samples.yaml \
      --id far --image evidence/<run>/top_far.png --seed 0.348 -0.005 \
      --seed-yaw-deg -2.1 --truth 0.375 -0.005 --truth-source touch_point

Without ``--seed`` the whole-table search is used; it is slower and known to
be weak on the translucent grid tray, so prefer a seed when you have one.
"""

import argparse
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
SCRIPTS = os.path.join(ROOT, 'scripts')
for path in (CORE, SCRIPTS):
    if path not in sys.path:
        sys.path.insert(0, path)

import yaml  # noqa: E402

import box_target as bt  # noqa: E402
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    RectangleError,
    scan_seeds,
)

SCHEMA = 'jcheng.perception.top_calib_samples.v1'
DEFAULT_FRAME = 'camera_color_optical_frame'
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
TRUTH_SOURCES = ('seated_slot', 'touch_point', 'wrist_view', 'ruler', 'other')
HEADER = """\
# Multi-point top-camera calibration samples (docs/TOP_CALIB_MULTIPOINT.md).
# seed_m is the RAW detector pose; truth_m is an independent cell-frame
# measurement. Written by scripts/top_calib_collect.py - entries can be edited
# by hand, but keep both fields and the truth_source.
"""


def _pair(value, name):
    """Return a two-element float list or exit."""
    try:
        numbers = [float(item) for item in value]
    except (TypeError, ValueError):
        raise SystemExit('{} must be two numbers'.format(name))
    if len(numbers) != 2 or not all(math.isfinite(v) for v in numbers):
        raise SystemExit('{} must be two finite numbers'.format(name))
    return numbers


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, resolution)``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    resolution = tuple(int(value) for value in payload['resolution'])
    return matrix, distortion, resolution


def _stored_path(path):
    """Return repo-relative when inside the repo, otherwise as given."""
    absolute = os.path.abspath(path)
    root = os.path.abspath(ROOT)
    if absolute == root or absolute.startswith(root + os.sep):
        return os.path.relpath(absolute, root)
    return path


def _load_manifest(path):
    """Return ``(frame, samples)`` from an existing manifest, or a fresh one."""
    if not os.path.isfile(path):
        return DEFAULT_FRAME, []
    with open(path, encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    if not isinstance(document, dict):
        raise SystemExit('{}: manifest must be a mapping'.format(path))
    if document.get('schema') != SCHEMA:
        raise SystemExit('{}: schema must be {!r}'.format(path, SCHEMA))
    samples = document.get('samples') or []
    if not isinstance(samples, list):
        raise SystemExit('{}: samples must be a list'.format(path))
    for entry in samples:
        if not isinstance(entry, dict) or not entry.get('id'):
            raise SystemExit(
                '{}: every sample needs an id'.format(path))
    return str(document.get('frame') or DEFAULT_FRAME), samples


def _detect(gray, camera_matrix, transform, args):
    """Measure the raw pose, seeded scan first, whole-table search second."""
    if args.seed is not None:
        found = scan_seeds(
            gray, camera_matrix, transform,
            args.seed, math.radians(args.seed_yaw_deg),
            args.length, args.width, args.height,
            radius_m=max(0.0, args.grid_mm) / 1000.0,
            step_m=max(0.5, args.grid_step_mm) / 1000.0,
            yaw_offsets_deg=[float(value)
                             for value in args.yaw_grid_deg.split(',')],
            max_rms_m=args.max_rms_mm / 1000.0,
            search_px=args.search_px, samples=args.fit_samples,
        )
        return found
    result, _candidate = bt.search_known_rectangle(
        gray, camera_matrix, transform,
        args.length, args.width, args.height,
        detect_kwargs={'search_px': args.search_px,
                       'samples': args.fit_samples})
    return result, max(edge.rms_m for edge in result.edges)


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--samples', required=True,
                        help='manifest to create or append to')
    parser.add_argument('--id', required=True)
    parser.add_argument('--image', required=True,
                        help='captured top frame (colour, 640x480)')
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--length', type=float, default=0.128)
    parser.add_argument('--width', type=float, default=0.086)
    parser.add_argument('--height', type=float, default=0.017)
    parser.add_argument('--seed', nargs=2, type=float, default=None,
                        help='rough raw pose (x y) for the edge fit')
    parser.add_argument('--seed-yaw-deg', type=float, default=0.0)
    parser.add_argument('--grid-mm', type=float, default=0.0,
                        help='dense seed scan radius (0 = single seed)')
    parser.add_argument('--grid-step-mm', type=float, default=3.0)
    parser.add_argument('--yaw-grid-deg', default='-2,0,2')
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--fit-samples', type=int, default=64)
    parser.add_argument('--max-rms-mm', type=float, default=2.5)
    parser.add_argument('--truth', nargs=2, type=float, required=True,
                        help='independently measured cell pose (x y)')
    parser.add_argument('--truth-yaw-deg', type=float, default=None)
    parser.add_argument('--truth-source', required=True,
                        choices=TRUTH_SOURCES)
    parser.add_argument('--truth-sigma-mm', type=float, default=None,
                        help='per-point truth uncertainty (seated slot ~1, '
                             'hand-guided touch ~3-5); recorded for the fit')
    parser.add_argument('--note', default='')
    parser.add_argument('--replace', action='store_true',
                        help='overwrite an existing sample with the same id')
    parser.add_argument('--print-only', action='store_true',
                        help='do not touch the manifest')
    args = parser.parse_args(argv)
    if args.grid_mm < 0 or args.grid_step_mm <= 0 or args.max_rms_mm <= 0:
        parser.error('grid and rms arguments must be positive')

    import cv2

    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    image = cv2.imread(args.image)
    if image is None:
        print('cannot read {}'.format(args.image), file=sys.stderr)
        return 2
    if (image.shape[1], image.shape[0]) != resolution:
        print('image is {}x{}, intrinsics are {}x{}'.format(
            image.shape[1], image.shape[0], *resolution), file=sys.stderr)
        return 2
    gray = cv2.cvtColor(
        cv2.undistort(image, camera_matrix, distortion), cv2.COLOR_BGR2GRAY)
    transform = bt._load_camera_transform(args.config, args.frame)
    try:
        detected = _detect(gray, camera_matrix, transform, args)
    except (RectangleError, bt.CellFrameError) as error:
        print('detection failed: {}'.format(error), file=sys.stderr)
        return 2
    if detected is None:
        print('no seed produced a fit inside {:.2f} mm; widen --grid-mm or '
              'move the seed'.format(args.max_rms_mm), file=sys.stderr)
        return 2
    result, rms_m = detected
    raw_xy = [float(result.center_m[0]), float(result.center_m[1])]
    raw_yaw_deg = float(np.degrees(result.yaw_rad))
    truth_xy = _pair(args.truth, '--truth')

    offset_mm = (np.array(truth_xy) - np.array(raw_xy)) * 1e3
    print('raw     x={:.4f} y={:.4f} yaw={:.2f} deg  (edge rms {:.2f} mm)'
          .format(raw_xy[0], raw_xy[1], raw_yaw_deg, rms_m * 1e3))
    print('truth   x={:.4f} y={:.4f} yaw={}  source={}'.format(
        truth_xy[0], truth_xy[1], 'n/a' if args.truth_yaw_deg is None
        else '{:.2f} deg'.format(args.truth_yaw_deg), args.truth_source))
    print('truth - raw  dx={:+.1f} mm  dy={:+.1f} mm  |d|={:.1f} mm'.format(
        offset_mm[0], offset_mm[1], float(np.linalg.norm(offset_mm))))
    if float(np.linalg.norm(offset_mm)) > 60.0:
        print('note: the error is larger than any registered correction; '
              'check the truth datum and the seed before trusting this pair',
              file=sys.stderr)

    stored_image = _stored_path(args.image)
    entry = {
        'id': args.id,
        'image': stored_image,
        'seed_m': [round(raw_xy[0], 6), round(raw_xy[1], 6)],
        'seed_yaw_deg': round(raw_yaw_deg, 3),
        'truth_m': [round(truth_xy[0], 6), round(truth_xy[1], 6)],
        'truth_yaw_deg': (None if args.truth_yaw_deg is None
                          else round(float(args.truth_yaw_deg), 3)),
        'truth_source': args.truth_source,
        'note': args.note,
    }
    if args.truth_sigma_mm is not None:
        entry['truth_sigma_mm'] = round(float(args.truth_sigma_mm), 2)
    if args.print_only:
        print(yaml.safe_dump(entry, sort_keys=False).rstrip())
        return 0

    frame, samples = _load_manifest(args.samples)
    if frame != args.frame:
        print('{}: manifest frame is {!r}, expected {!r}'.format(
            args.samples, frame, args.frame), file=sys.stderr)
        return 2
    existing = [index for index, item in enumerate(samples)
                if item['id'] == args.id]
    if existing and not args.replace:
        print('{}: id {!r} already exists (use --replace)'.format(
            args.samples, args.id), file=sys.stderr)
        return 2
    if existing:
        samples[existing[0]] = entry
    else:
        samples.append(entry)
    document = {'schema': SCHEMA, 'frame': frame, 'samples': samples}
    os.makedirs(os.path.dirname(os.path.abspath(args.samples)), exist_ok=True)
    with open(args.samples, 'w', encoding='utf-8') as handle:
        handle.write(HEADER)
        yaml.safe_dump(document, handle, sort_keys=False)
    print('wrote {} sample(s) to {}'.format(len(samples), args.samples))
    return 0


if __name__ == '__main__':
    sys.exit(main())
