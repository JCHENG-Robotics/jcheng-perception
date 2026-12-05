#!/usr/bin/env python3
"""Wrist-camera tray truth: known-rectangle pose in the cell frame.

This is the reference measurement for the multi-point study
(``docs/TOP_CALIB_MULTIPOINT.md`` §0). It composes

    T_cell_cam = T_cell_base @ FK(joints, wrist chain) @ T_flange_cam

with the 2026-12-03 working-range chain and the calibrated hand-eye, then
fits the known rectangle in the wrist image. The result is independent of the
top-camera path (the two share only the `cell -> base_link` design
translation), and the chain's held-out error was 4.5/2.4/7.0 mm.

    python3 scripts/wrist_tray_truth.py \
      --image wrist.png --joints "2.1,71.0,-40.0,88.0,0.0,3.0" \
      --seed 0.22 0.01 --grid-mm 20 --json

The seed is only a starting point for the local fit; it is usually the top
camera's rough pose. The wrist image must be already captured (the colour
stream belongs to the SDK on the cell host) and undistorted by this tool.

Working-range warning: the chain was fitted over j2 67-88 deg and j4 ~90 deg.
Outside that band the answer is not backed by the held-out validation and the
tool says so.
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
DEFAULT_KINEMATICS = os.path.join(
    ROOT, 'config', 'wrist_kinematics_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'wrist_intrinsics_result.json')
DEFAULT_SYSTEM_ROOT = os.path.join(
    os.path.dirname(ROOT), 'jcheng-system')


def _system_core(system_root):
    """Import the system kinematics (operator scripts only, not the core)."""
    path = os.path.join(system_root, 'ros2_ws', 'src', 'jcheng_system_core')
    if not os.path.isdir(path):
        raise SystemExit(
            'system core not found at {}; pass --system-root'.format(path))
    if path not in sys.path:
        sys.path.insert(0, path)
    import jcheng_system_core.kinematics as kinematics  # noqa: E402
    return kinematics


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, resolution)``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1),
            tuple(int(value) for value in payload['resolution']))


def wrist_camera_extrinsic(registry, kinematics, joints_deg, kinematics_path):
    """Return ``(T_cell_cam, working_range_flags)`` for one arm pose."""
    chain = kinematics.ArmChain.from_file(kinematics_path)
    tool = {item.name: item for item in registry.tools}[
        'wrist_camera_left'].matrix
    base_from_flange = kinematics.forward(
        chain, [math.radians(value) for value in joints_deg])
    cell_from_base = transform_between(
        registry, registry.root_frame, registry.base_frame)
    cell_from_cam = cell_from_base @ base_from_flange @ tool
    j2, j4 = joints_deg[1], joints_deg[3]
    flags = []
    if not 67.0 <= j2 <= 88.0:
        flags.append('j2 {:.1f} deg is outside the fitted 67-88 deg band'.format(j2))
    if not 57.0 <= j4 <= 89.0:
        flags.append('j4 {:.1f} deg is outside the fitted 57-89 deg band'.format(j4))
    return cell_from_cam, flags


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--image', required=True)
    parser.add_argument('--joints', required=True,
                        help='six bus joint angles in degrees at capture')
    parser.add_argument('--seed', nargs=2, type=float, required=True,
                        help='rough tray centre in the cell frame (m)')
    parser.add_argument('--seed-yaw-deg', type=float, default=0.0)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--kinematics', default=DEFAULT_KINEMATICS)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--system-root', default=DEFAULT_SYSTEM_ROOT)
    parser.add_argument('--length', type=float, default=0.128)
    parser.add_argument('--width', type=float, default=0.086)
    parser.add_argument('--height', type=float, default=0.017,
                        help='tray top-face height for the plane fit')
    parser.add_argument('--grid-mm', type=float, default=20.0)
    parser.add_argument('--grid-step-mm', type=float, default=2.0)
    parser.add_argument('--yaw-grid-deg', default='-6,-3,0,3,6')
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--fit-samples', type=int, default=64)
    parser.add_argument('--max-rms-mm', type=float, default=2.5)
    parser.add_argument('--out', default=None)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    import cv2

    try:
        joints = [float(value) for value in
                  args.joints.replace(',', ' ').split()]
    except ValueError:
        raise SystemExit('--joints must be six numbers')
    if len(joints) != 6:
        raise SystemExit('--joints must be six numbers, got %d' % len(joints))

    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    image = cv2.imread(args.image)
    if image is None:
        print('cannot read {}'.format(args.image), file=sys.stderr)
        return 2
    if (image.shape[1], image.shape[0]) != resolution:
        print('image is {}x{}, intrinsics are {}x{}'.format(
            image.shape[1], image.shape[0], *resolution), file=sys.stderr)
        return 2

    registry = load_cell_frame(args.config)
    kinematics = _system_core(args.system_root)
    cell_from_cam, flags = wrist_camera_extrinsic(
        registry, kinematics, joints, args.kinematics)
    for flag in flags:
        print('warning: {}'.format(flag), file=sys.stderr)

    gray = cv2.cvtColor(
        cv2.undistort(image, camera_matrix, distortion), cv2.COLOR_BGR2GRAY)
    found = scan_seeds(
        gray, camera_matrix, cell_from_cam, args.seed,
        math.radians(args.seed_yaw_deg), args.length, args.width,
        args.height,
        radius_m=max(0.0, args.grid_mm) / 1000.0,
        step_m=max(0.5, args.grid_step_mm) / 1000.0,
        yaw_offsets_deg=[float(value)
                         for value in args.yaw_grid_deg.split(',')],
        max_rms_m=args.max_rms_mm / 1000.0,
        search_px=args.search_px, samples=args.fit_samples)
    if found is None:
        print('no wrist fit inside the gates; check the seed and the image',
              file=sys.stderr)
        return 2
    result, rms_m = found

    report = {
        'schema': 'jcheng.perception.wrist_truth_report.v1',
        'generated': datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        'image': os.path.relpath(os.path.abspath(args.image), ROOT),
        'joints_deg': joints,
        'cell_from_camera': cell_from_cam.tolist(),
        'center_m': [float(result.center_m[0]), float(result.center_m[1]),
                     float(result.center_m[2])],
        'yaw_deg': float(np.degrees(result.yaw_rad)),
        'edge_rms_mm': rms_m * 1e3,
        'height_m': args.height,
        'working_range_warnings': flags,
        'source': {'kinematics': os.path.relpath(args.kinematics, ROOT),
                   'intrinsics': os.path.relpath(args.intrinsics, ROOT)},
    }
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=2, sort_keys=True)
            handle.write('\n')
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0
    print('wrist truth  x=%.4f y=%.4f z=%.4f  yaw=%.2f deg  edge rms %.2f mm'
          % (report['center_m'][0], report['center_m'][1],
             report['center_m'][2], report['yaw_deg'],
             report['edge_rms_mm']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
