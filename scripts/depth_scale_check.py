#!/usr/bin/env python3
"""Recover the depth scale from an object of known size.

The depth path multiplies raw Y16 values by ``depth_scale`` before treating
them as metres. That number was chosen to put the observed table plane at
z = 0, which is a *plane* constraint and says nothing about metric size: a
wrong scale still lands the plane at zero if everything shrinks together. The
quantity that does constrain it is a **known length**.

This tool measures the tray's four top-face corners in the colour image, takes
their depth, and sweeps the scale until the reconstructed 3-D sides match the
known 128 x 86 mm. It reports the implied scale, the side lengths at that scale
and at the deployed one, and the residual of each.


    python3 scripts/depth_scale_check.py \
      --depth slot2/depth_raw.npy --meta slot2/meta.json \
      --image slot2/color.png --seed 0.199 0.002 --height 0.044

Interpretation: if the best scale is ~1.0, the raw depth is already
millimetres and the deployed 0.8446 shrinks every length by 16 %. The table
plane landing at zero must then be explained by the extrinsic z or the D2C
registration, not by the depth unit.
"""

import argparse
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
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    project_plane_points,
    projection_homography,
    scan_seeds,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')


def _intrinsics(path):
    """Return ``(K, D, resolution)``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1),
            tuple(int(value) for value in payload['resolution']))


def _patch_depth(depth_raw, u, v, radius=1):
    """Median raw depth in a small patch, ignoring zeros and sentinels."""
    values = []
    for du in range(-radius, radius + 1):
        for dv in range(-radius, radius + 1):
            value = float(depth_raw[v + dv, u + du])
            if 50.0 < value < 10000.0:
                values.append(value)
    if not values:
        raise SystemExit('no valid depth at pixel ({}, {})'.format(u, v))
    return float(np.median(values))


def corners_m(centre, yaw_deg, length_m, width_m):
    """Return the four top-face corners in cell xy."""
    angle = math.radians(yaw_deg)
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    local = np.array([[-length_m / 2, -width_m / 2],
                      [length_m / 2, -width_m / 2],
                      [length_m / 2, width_m / 2],
                      [-length_m / 2, width_m / 2]])
    return local @ rotation.T + np.asarray(centre, dtype=float)


def side_lengths(points):
    """Return ``(long, short, long2, short2)`` 3-D side lengths in metres."""
    lengths = [float(np.linalg.norm(points[(index + 1) % 4] - points[index]))
               for index in range(4)]
    return lengths[0], lengths[1], lengths[2], lengths[3]


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--depth', required=True, help='raw Y16 frame (.npy)')
    parser.add_argument('--meta', required=True)
    parser.add_argument('--image', required=True, help='colour frame')
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default='camera_color_optical_frame')
    parser.add_argument('--seed', nargs=2, type=float, required=True)
    parser.add_argument('--seed-yaw-deg', type=float, default=0.0)
    parser.add_argument('--height', type=float, default=0.044,
                        help='tray top-face height for the corner fit')
    parser.add_argument('--length', type=float, default=0.128)
    parser.add_argument('--width', type=float, default=0.086)
    parser.add_argument('--grid-mm', type=float, default=20.0)
    parser.add_argument('--region_m', type=float, default=0.05,
                        help='search radius around the fitted centre')
    parser.add_argument('--band_m', type=float, default=0.006,
                        help='plane band that counts as the top face')
    parser.add_argument('--min_points', type=int, default=200)
    parser.add_argument('--scales', default='0.80,0.85,0.90,0.95,1.00,1.05')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    import cv2

    camera_matrix, distortion, resolution = _intrinsics(args.intrinsics)
    with open(args.meta, encoding='utf-8') as handle:
        meta = json.load(handle)
    deployed = meta.get('depth_scale')
    registry = load_cell_frame(args.config)
    cell_from_cam = transform_between(registry, 'cell', args.frame)

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read {}'.format(args.image))
    gray = cv2.cvtColor(
        cv2.undistort(image, camera_matrix, distortion), cv2.COLOR_BGR2GRAY)
    found = scan_seeds(
        gray, camera_matrix, cell_from_cam, args.seed,
        math.radians(args.seed_yaw_deg), args.length, args.width, args.height,
        radius_m=args.grid_mm / 1000.0, step_m=0.003,
        yaw_offsets_deg=[-6, -3, 0, 3, 6], max_rms_m=0.003,
        search_px=16, samples=64)
    if found is None:
        raise SystemExit('the colour fit failed; check the seed')
    result, _rms = found
    homography = projection_homography(camera_matrix, cell_from_cam,
                                       args.height)
    corners_cell = corners_m(result.center_m[:2],
                             math.degrees(result.yaw_rad),
                             args.length, args.width)
    pixels = project_plane_points(corners_cell, homography)

    depth_raw = np.load(args.depth).astype(np.float64)
    if depth_raw.ndim != 2:
        raise SystemExit('depth must be a single 2-D frame')
    raw_values = [_patch_depth(depth_raw, int(round(u)), int(round(v)))
                  for u, v in pixels]
    print('colour fit   centre (%.4f, %.4f) yaw %+.2f  corners px %s'
          % (result.center_m[0], result.center_m[1],
             math.degrees(result.yaw_rad),
             [['%.0f' % c for c in p] for p in pixels]))
    print('raw depth at corners (mm) %s' % ['%.0f' % v for v in raw_values])
    print('deployed depth_scale: %s' % deployed)

    # --- measure the top face from the *point cloud*, not from corner pixels:
    # a corner patch is half object and half background, which is what made the
    # first attempt unusable. Points near the fitted plane give the extent.
    u_axis = np.array([math.cos(result.yaw_rad), math.sin(result.yaw_rad)])
    v_axis = np.array([-math.sin(result.yaw_rad), math.cos(result.yaw_rad)])
    centre = np.asarray(result.center_m[:2], dtype=float)
    region_m = args.region_m
    pixel_centre = project_plane_points([centre], homography)[0]
    span_px = int(round(region_m / 0.0006)) + 4
    u0 = max(0, int(pixel_centre[0]) - span_px)
    u1 = min(depth_raw.shape[1] - 1, int(pixel_centre[0]) + span_px)
    v0 = max(0, int(pixel_centre[1]) - span_px)
    v1 = min(depth_raw.shape[0] - 1, int(pixel_centre[1]) + span_px)

    grid_u, grid_v = np.meshgrid(np.arange(u0, u1 + 1), np.arange(v0, v1 + 1))
    raw_patch = depth_raw[v0:v1 + 1, u0:u1 + 1].astype(np.float64)
    valid = (raw_patch > 50.0) & (raw_patch < 10000.0)
    rays_px = np.column_stack([
        (grid_u[valid].ravel() - camera_matrix[0, 2]) / camera_matrix[0, 0],
        (grid_v[valid].ravel() - camera_matrix[1, 2]) / camera_matrix[1, 1],
        np.ones(int(valid.sum()))])

    results = []
    for scale in [float(value) for value in args.scales.split(',')]:
        metres = raw_patch[valid].ravel() * scale / 1000.0
        points_cam = rays_px * metres[:, None]
        points_cell = (cell_from_cam @ np.column_stack(
            [points_cam, np.ones(len(points_cam))]).T).T[:, :3]
        near = np.linalg.norm(points_cell[:, :2] - centre, axis=1) < region_m
        inside = points_cell[near]
        if len(inside) < args.min_points:
            results.append((scale, None, float('nan')))
            continue
        # the face is the highest z-cluster in the region: a fixed height would
        # only work at one scale, which is the parameter under test
        order = np.argsort(inside[:, 2])
        ordered = inside[order]
        gaps = np.diff(ordered[:, 2])
        split = len(ordered)
        for index in range(len(gaps) - 1, -1, -1):
            if gaps[index] > 0.015 and len(ordered) - index - 1 >= args.min_points:
                split = index + 1
                break
        face = ordered[split:]
        on_face = np.abs(face[:, 2] - np.median(face[:, 2])) < args.band_m
        keep = face[on_face]
        if len(keep) < args.min_points:
            results.append((scale, None, float('nan')))
            continue
        along_u = (keep[:, :2] - centre) @ u_axis
        along_v = (keep[:, :2] - centre) @ v_axis
        length = float(np.percentile(along_u, 99) - np.percentile(along_u, 1))
        width = float(np.percentile(along_v, 99) - np.percentile(along_v, 1))
        error = abs(length - args.length) + abs(width - args.width)
        results.append((scale, (length, width, len(keep)), error))
        print('scale %.4f  long %.1f mm  short %.1f mm  points %d  error %.1f mm'
              % (scale, length * 1e3, width * 1e3, len(keep), error * 1e3))

    scored = [item for item in results if item[1] is not None
              and np.isfinite(item[2])]
    if not scored:
        raise SystemExit('no scale produced enough points on the face')
    best = min(scored, key=lambda item: item[2])
    print()
    print('best scale %.4f  (long %.1f mm, short %.1f mm, %d points)'
          % (best[0], best[1][0] * 1e3, best[1][1] * 1e3, best[1][2]))
    if args.json:
        payload = {
            'best_scale': best[0],
            'deployed_scale': deployed,
            'corners_px': pixels.tolist(),
            'raw_depth_mm': raw_values,
            'scales': [{'scale': scale,
                        'sides_mm': None if sides is None
                        else [sides[0] * 1e3, sides[1] * 1e3],
                        'points': None if sides is None else sides[2],
                        'error_mm': None if not np.isfinite(error)
                        else error * 1e3}
                       for scale, sides, error in results],
        }
        print(json.dumps(payload, indent=2, sort_keys=True))
    return 0


if __name__ == '__main__':
    sys.exit(main())
