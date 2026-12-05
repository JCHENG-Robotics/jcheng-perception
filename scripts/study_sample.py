#!/usr/bin/env python3
"""Compose one 9+3 study sample from a top frame, a wrist frame and the joints.

The study (``docs/TOP_CALIB_MULTIPOINT.md`` §0) needs, per tray position:

* the **raw** top-camera detection (no view_bias) - the thing being calibrated;
* an independent **wrist-chain truth** at the same tray pose;
* the tray's known top height (flat 44 mm, on the four-block riser 201.6 mm);
* a role (``fit`` or ``validation``).

Doing that by hand is four commands and easy to get wrong, so this wraps both
measurements into one call. Order: the wrist fit runs first (from the operator
seed), then its result seeds the top fit, so the top detection never depends on
a YOLO guess; the wrist image is the measurement either way.

    python3 scripts/study_sample.py \
      --manifest evidence/study_20261206/samples.yaml --id F1 --role fit \
      --top-image top_F1.png --wrist-image wrist_F1.png \
      --seed 0.24 0.02 --joints "0,80,-70,88,0,0" --tray-height-m 0.044

The tool refuses (exit 2) when either measurement fails, when the wrist pose
leaves the fitted working range *and* ``--allow-out-of-range`` is not set, or
when the two truths disagree by more than ``--max-disagreement-mm`` (usually
the tray moved between the two captures).
"""

import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
sys.path.insert(0, os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core'))

import yaml  # noqa: E402

import wrist_tray_truth as wrist  # noqa: E402
from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import scan_seeds  # noqa: E402

SCHEMA = 'jcheng.perception.top_calib_samples.v1'
ROLES = ('fit', 'validation')
FRAME = 'camera_color_optical_frame'
HEADER = """\
# 9-fit + 3-validation study samples (docs/TOP_CALIB_MULTIPOINT.md §0).
# seed_m is the RAW top-camera pose; truth_m is the wrist-chain truth taken at
# the same tray pose. tray_height_m records the known top-face height (flat
# tray 0.044, on the four-block riser 0.2016) so the plane height is fitted
# together with the lateral correction. Written by scripts/study_sample.py.
"""


def _load_manifest(path):
    """Return ``(samples)`` from an existing manifest, or an empty list."""
    if not os.path.isfile(path):
        return []
    with open(path, encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    if not isinstance(document, dict) or document.get('schema') != SCHEMA:
        raise SystemExit('{}: not a study manifest'.format(path))
    samples = document.get('samples') or []
    if not isinstance(samples, list):
        raise SystemExit('{}: samples must be a list'.format(path))
    return samples


def expected_raw_seed(truth, camera_position, h_assumed, h_true):
    """Return the seed that lands near the *reported* pose at ``h_assumed``.

    The detector maps pixels through the assumed plane, so when the tray's real
    top is far from that plane the reported pose sits a long way from the truth
    and would break the detector's 20 mm seed-shift gate. This shifts the seed
    by the ray prediction of that error: ``(h_assumed - h_true) * d_xy / d_z``.
    """
    target = np.array([truth[0], truth[1], h_assumed], dtype=float)
    ray = target - np.asarray(camera_position, dtype=float)
    if abs(ray[2]) < 1e-9:
        return (float(truth[0]), float(truth[1]))
    factor = (h_assumed - h_true) / ray[2]
    return (float(truth[0] + factor * ray[0]),
            float(truth[1] + factor * ray[1]))


def _detect(image_path, camera_matrix, distortion, transform, seed,
            seed_yaw_deg, height_m, args):
    """Return ``(x, y, yaw_deg, edge_rms_mm)`` or ``None``."""
    import cv2

    image = cv2.imread(image_path)
    if image is None:
        raise SystemExit('cannot read {}'.format(image_path))
    gray = cv2.cvtColor(
        cv2.undistort(image, camera_matrix, distortion), cv2.COLOR_BGR2GRAY)
    found = scan_seeds(
        gray, camera_matrix, transform, seed, np.radians(seed_yaw_deg),
        args.length, args.width, height_m,
        radius_m=max(0.0, args.grid_mm) / 1000.0,
        step_m=max(0.5, args.grid_step_mm) / 1000.0,
        yaw_offsets_deg=[float(value)
                         for value in args.yaw_grid_deg.split(',')],
        max_rms_m=args.max_rms_mm / 1000.0,
        search_px=args.search_px, samples=args.fit_samples)
    if found is None:
        return None
    result, rms_m = found
    return (float(result.center_m[0]), float(result.center_m[1]),
            float(np.degrees(result.yaw_rad)), rms_m * 1e3)


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--manifest', required=True)
    parser.add_argument('--id', required=True)
    parser.add_argument('--role', choices=ROLES, default='fit')
    parser.add_argument('--top-image', required=True)
    parser.add_argument('--wrist-image', required=True)
    parser.add_argument('--joints', required=True,
                        help='six bus joint angles (deg) at the wrist capture')
    parser.add_argument('--seed', nargs=2, type=float, required=True,
                        help='rough tray centre in the cell frame (m)')
    parser.add_argument('--seed-yaw-deg', type=float, default=0.0)
    parser.add_argument('--tray-height-m', type=float, default=0.044)
    parser.add_argument('--top-height-m', type=float, default=0.017,
                        help='plane height of the deployed top detection')
    parser.add_argument('--config', default=wrist.DEFAULT_CONFIG)
    parser.add_argument('--kinematics', default=wrist.DEFAULT_KINEMATICS)
    parser.add_argument('--top-intrinsics',
                        default=os.path.join(
                            ROOT, 'evidence', 'calibration_20261130_cell_frame',
                            'top_intrinsics_result.json'))
    parser.add_argument('--wrist-intrinsics',
                        default=wrist.DEFAULT_INTRINSICS)
    parser.add_argument('--system-root', default=wrist.DEFAULT_SYSTEM_ROOT)
    parser.add_argument('--length', type=float, default=0.128)
    parser.add_argument('--width', type=float, default=0.086)
    parser.add_argument('--grid-mm', type=float, default=10.0)
    parser.add_argument('--grid-step-mm', type=float, default=2.0)
    parser.add_argument('--yaw-grid-deg', default='-6,-3,0,3,6')
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--fit-samples', type=int, default=64)
    parser.add_argument('--max-rms-mm', type=float, default=2.5)
    parser.add_argument('--truth-sigma-mm', type=float, default=5.0)
    parser.add_argument('--max-disagreement-mm', type=float, default=40.0)
    parser.add_argument('--allow-out-of-range', action='store_true')
    parser.add_argument('--no-seed-shift', action='store_true',
                        help='seed the top fit at the truth, not at the '
                             'height-shifted expected pose')
    parser.add_argument('--note', default='')
    parser.add_argument('--replace', action='store_true')
    parser.add_argument('--print-only', action='store_true')
    args = parser.parse_args(argv)

    try:
        joints = [float(value) for value in
                  args.joints.replace(',', ' ').split()]
    except ValueError:
        raise SystemExit('--joints must be six numbers')
    if len(joints) != 6:
        raise SystemExit('--joints must be six numbers')

    registry = load_cell_frame(args.config)
    kinematics = wrist._system_core(args.system_root)
    cell_from_cam, flags = wrist.wrist_camera_extrinsic(
        registry, kinematics, joints, args.kinematics)
    if flags and not args.allow_out_of_range:
        for flag in flags:
            print('refusing: {} (use --allow-out-of-range to override)'.format(
                flag), file=sys.stderr)
        return 2

    wrist_k, wrist_d, _ = wrist._load_intrinsics(args.wrist_intrinsics)
    truth = _detect(
        args.wrist_image, wrist_k, wrist_d, cell_from_cam, args.seed,
        args.seed_yaw_deg, args.tray_height_m, args)
    if truth is None:
        print('wrist fit failed; check the seed and the image', file=sys.stderr)
        return 2

    top_k, top_d, _ = wrist._load_intrinsics(args.top_intrinsics)
    top_transform = transform_between(registry, 'cell', FRAME)
    seed = truth[:2]
    shift_mm = 0.0
    if not args.no_seed_shift:
        seed = expected_raw_seed(truth, top_transform[:3, 3],
                                 args.top_height_m, args.tray_height_m)
        shift_mm = float(np.hypot(seed[0] - truth[0], seed[1] - truth[1]) * 1e3)
        if seed != (truth[0], truth[1]):
            print('seed shifted %.1f mm for the %.1f mm height mismatch'
                  % (shift_mm, (args.tray_height_m - args.top_height_m) * 1e3))
    raw = _detect(
        args.top_image, top_k, top_d, top_transform, seed,
        truth[2], args.top_height_m, args)
    if raw is None:
        print('top fit failed; check the top image', file=sys.stderr)
        return 2

    disagreement = float(np.hypot(raw[0] - truth[0], raw[1] - truth[1]) * 1e3)
    print('wrist truth  x=%.4f y=%.4f yaw=%+.2f  edge rms %.2f mm'
          % (truth[0], truth[1], truth[2], truth[3]))
    print('top raw      x=%.4f y=%.4f yaw=%+.2f  edge rms %.2f mm  (h=%.4f)'
          % (raw[0], raw[1], raw[2], raw[3], args.top_height_m))
    print('disagreement %.1f mm  (the quantity under study)' % disagreement)
    if disagreement > args.max_disagreement_mm:
        print('refusing: %.1f mm > %.1f mm; the tray probably moved between the '
              'two captures'.format(disagreement, args.max_disagreement_mm),
              file=sys.stderr)
        return 2

    entry = {
        'id': args.id,
        'image': os.path.relpath(os.path.abspath(args.top_image), ROOT),
        'seed_m': [round(raw[0], 6), round(raw[1], 6)],
        'seed_yaw_deg': round(raw[2], 3),
        'truth_m': [round(truth[0], 6), round(truth[1], 6)],
        'truth_yaw_deg': round(truth[2], 3),
        'truth_source': 'wrist_view',
        'role': args.role,
        'tray_height_m': args.tray_height_m,
        'truth_sigma_mm': args.truth_sigma_mm,
        'top_height_m': args.top_height_m,
        'top_edge_rms_mm': round(raw[3], 3),
        'top_seed_shift_mm': round(shift_mm, 3),
        'wrist_edge_rms_mm': round(truth[3], 3),
        'joints_deg': joints,
        'note': args.note,
    }
    if args.print_only:
        print(yaml.safe_dump(entry, sort_keys=False).rstrip())
        return 0

    samples = _load_manifest(args.manifest)
    existing = [index for index, item in enumerate(samples)
                if item.get('id') == args.id]
    if existing and not args.replace:
        print('{}: id {!r} already exists (use --replace)'.format(
            args.manifest, args.id), file=sys.stderr)
        return 2
    if existing:
        samples[existing[0]] = entry
    else:
        samples.append(entry)
    os.makedirs(os.path.dirname(os.path.abspath(args.manifest)), exist_ok=True)
    with open(args.manifest, 'w', encoding='utf-8') as handle:
        handle.write(HEADER)
        yaml.safe_dump({'schema': SCHEMA, 'frame': FRAME, 'samples': samples},
                       handle, sort_keys=False)
    print('wrote {} sample(s) to {}'.format(len(samples), args.manifest))
    return 0


if __name__ == '__main__':
    sys.exit(main())
