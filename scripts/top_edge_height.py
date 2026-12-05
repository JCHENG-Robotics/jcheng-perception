#!/usr/bin/env python3
"""Solve the plane height the top-camera edge fit effectively measures.

The known-rectangle detector back-projects the fitted rectangle through a
plane at ``--height``. That height is a free parameter worth ~1 mm of cell x
per millimetre of height, and the edge RMS stays at zero for every choice, so
the detector cannot pick it. Given one **independently measured** tray pose,
this tool sweeps the height and reports the one that reproduces the truth,
together with the local sensitivity and the height uncertainty implied by the
truth's own sigma.

    python3 scripts/top_edge_height.py \
      --image evidence/.../slot2/color.png \
      --seed 0.199 0.002 --seed-yaw-deg 1.0 \
      --truth 0.1938 0.0023 --truth-sigma-mm 5 \
      --grid-mm 25

The output is a *measurement*, not a config edit: change a default height only
after a physical check with a straight edge of known height (the dependence is
a property of the edge fit, not of the ray geometry - see the 2026-12-04
record, where x moves the opposite way from a pure ray shift).
"""

import argparse
import datetime
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import scan_seeds  # noqa: E402

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_FRAME = 'camera_color_optical_frame'


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, resolution)``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1),
            tuple(int(value) for value in payload['resolution']))


def _detect_at(gray, camera_matrix, transform, seed, seed_yaw_deg, args,
               height_m):
    """Return ``(x, y)`` at one plane height, or ``None``."""
    found = scan_seeds(
        gray, camera_matrix, transform, seed, math.radians(seed_yaw_deg),
        args.length, args.width, height_m,
        radius_m=max(0.0, args.grid_mm) / 1000.0,
        step_m=max(0.5, args.grid_step_mm) / 1000.0,
        yaw_offsets_deg=[float(value) for value in args.yaw_grid_deg.split(',')],
        max_rms_m=args.max_rms_mm / 1000.0,
        search_px=args.search_px, samples=args.fit_samples)
    if found is None:
        return None
    result, _rms = found
    return float(result.center_m[0]), float(result.center_m[1])


def sweep(detect, truth, args):
    """Return the sweep rows ``(h, x, y, err_x, err_y, |err|)``."""
    rows = []
    height = args.h_min
    while height <= args.h_max + 1e-12:
        point = detect(height)
        if point is not None:
            dx = (point[0] - truth[0]) * 1e3
            dy = (point[1] - truth[1]) * 1e3
            rows.append((height, point[0], point[1], dx, dy,
                         float(math.hypot(dx, dy))))
        height += args.h_step
    return rows


def _slope(rows, index):
    """Return ``(dx/dh, dy/dh)`` in mm per mm around one sweep index."""
    low = max(0, index - 1)
    high = min(len(rows) - 1, index + 1)
    if high == low:
        return 0.0, 0.0
    dh_mm = (rows[high][0] - rows[low][0]) * 1e3
    return ((rows[high][3] - rows[low][3]) / dh_mm,
            (rows[high][4] - rows[low][4]) / dh_mm)


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--image', required=True)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--seed', nargs=2, type=float, required=True)
    parser.add_argument('--seed-yaw-deg', type=float, default=0.0)
    parser.add_argument('--truth', nargs=2, type=float, required=True,
                        help='independently measured tray centre (cell m)')
    parser.add_argument('--truth-sigma-mm', type=float, default=5.0)
    parser.add_argument('--length', type=float, default=0.128)
    parser.add_argument('--width', type=float, default=0.086)
    parser.add_argument('--h-min', type=float, default=0.0)
    parser.add_argument('--h-max', type=float, default=0.05)
    parser.add_argument('--h-step', type=float, default=0.001)
    parser.add_argument('--grid-mm', type=float, default=0.0)
    parser.add_argument('--grid-step-mm', type=float, default=3.0)
    parser.add_argument('--yaw-grid-deg', default='-2,0,2')
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--fit-samples', type=int, default=64)
    parser.add_argument('--max-rms-mm', type=float, default=2.5)
    parser.add_argument('--out', default=None)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)
    if not args.h_max > args.h_min or args.h_step <= 0:
        parser.error('need h_max > h_min and h_step > 0')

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
    registry = load_cell_frame(args.config)
    transform = transform_between(registry, 'cell', args.frame)

    def detect(height):
        return _detect_at(gray, camera_matrix, transform, tuple(args.seed),
                          args.seed_yaw_deg, args, height)

    rows = sweep(detect, args.truth, args)
    if len(rows) < 2:
        print('need at least two heights with a valid fit', file=sys.stderr)
        return 2
    best_index = min(range(len(rows)), key=lambda index: rows[index][5])
    best = rows[best_index]
    dx_dh, dy_dh = _slope(rows, best_index)
    sigma_m = args.truth_sigma_mm / 1e3
    sensitivity = max(abs(dx_dh), abs(dy_dh), 1e-9)
    height_sigma_mm = (sigma_m / sensitivity) * 1e3 if sensitivity > 0 else None

    report = {
        'schema': 'jcheng.perception.edge_height_report.v1',
        'generated': datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        'image': os.path.relpath(os.path.abspath(args.image), ROOT),
        'truth_m': args.truth,
        'truth_sigma_mm': args.truth_sigma_mm,
        'seed_m': args.seed,
        'best_height_m': best[0],
        'best_error_mm': {'x': best[3], 'y': best[4], 'norm': best[5]},
        'slopes_mm_per_mm': {'x': dx_dh, 'y': dy_dh},
        'height_sigma_mm': height_sigma_mm,
        'sweep': [
            {'h_m': row[0], 'x': row[1], 'y': row[2],
             'err_x_mm': row[3], 'err_y_mm': row[4], 'err_mm': row[5]}
            for row in rows],
    }
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=2, sort_keys=True)
            handle.write('\n')
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0
    print('h (m)      x        y        err_x   err_y   |err|')
    for row in rows:
        print('%.4f  %.4f  %+.4f  %+6.1f  %+6.1f  %6.1f' % (
            row[0], row[1], row[2], row[3], row[4], row[5]))
    print()
    print('best height %.4f m  (err x %+.1f, y %+.1f mm)' % (
        best[0], best[3], best[4]))
    print('slopes: dx/dh %.2f mm/mm, dy/dh %.2f mm/mm' % (dx_dh, dy_dh))
    if height_sigma_mm is not None:
        print('height uncertainty from truth sigma: +-%.1f mm' % height_sigma_mm)
    if abs(best[4]) > 1.5 * args.truth_sigma_mm:
        print('note: the y error does not vanish at this height (%.1f mm); '
              'another error source (view bias) is present' % best[4],
              file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
