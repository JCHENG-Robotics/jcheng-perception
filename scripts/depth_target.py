#!/usr/bin/env python3
"""Measure a table object's top face from one registered depth frame.

The depth frame must be registered to the calibrated colour camera (the
Gemini 335L ``D2C_SW`` stream) and stored as a uint16 ``.npy`` in the
capture's raw units. ``scripts/depth_capture.py`` writes that file plus the
``meta.json`` with the colour intrinsics, distortion and stream profiles; the
cell registry supplies ``cell -> camera_color_optical_frame``.

The raw unit is calibrated against the cell table plane: the depth source
profile (``config/cell_piper_x_depth.yaml``) records ``depth_scale``
(a multiplier on the raw millimetre-nominal values). ``--check-table`` re-estimates the scale from the frame
itself and prints the table residual; ``--auto-scale`` uses that estimate for
the measurement.

Offline (no device):
    python3 scripts/depth_target.py --depth capture/depth_raw.npy \
      --meta capture/meta.json --json

With a preview over the colour frame:
    python3 scripts/depth_target.py --depth capture/depth_raw.npy \
      --meta capture/meta.json --color capture/color.png \
      --preview preview.png --json

The output JSON carries ``center_m``/``transform``/``stamp`` like the colour
``box_target.py`` payload, plus the depth-specific size, height, fill and
table diagnostics. The transform is ``cell -> target``: origin at the
top-face centre, +x along the long side, +y along the short side, +z up.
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

import yaml  # noqa: E402

from jcheng_perception_core.cell_frame import (  # noqa: E402
    CellFrameError,
    apply_view_bias,
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.depth_target import (  # noqa: E402
    DepthCamera,
    DepthTargetError,
    detect_depth_target,
    estimate_depth_scale,
    target_transform,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_DEPTH_CONFIG = os.path.join(
    ROOT, 'config', 'cell_piper_x_depth.yaml')
DEFAULT_FRAME = 'camera_color_optical_frame'


def _load_camera_transform(path, frame):
    try:
        registry = load_cell_frame(path)
        return transform_between(registry, 'cell', frame)
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> {}: {}'.format(frame, error))


def _load_depth_config(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


def _load_meta(path):
    with open(path, encoding='utf-8') as handle:
        return json.load(handle)


def _load_depth(path):
    depth = np.load(path)
    if depth.ndim != 2:
        raise SystemExit('depth file must be 2-D, got {}'.format(depth.shape))
    return depth.astype(np.float64) / 1000.0


def _resolve_scale(args, meta, depth_config):
    if args.scale is not None:
        return float(args.scale), 'argument'
    if meta.get('depth_scale') is not None:
        return float(meta['depth_scale']), 'meta'
    camera = depth_config.get('camera') or {}
    if camera.get('depth_scale') is not None:
        return float(camera['depth_scale']), 'depth-config'
    return 1.0, 'default'


def _project(preview, camera, transform, center, yaw, length, width, height,
             colour, colour_image):
    """Draw the target rectangle on a colour image (needs OpenCV)."""
    import cv2

    matrix = np.asarray(transform, dtype=np.float64)
    camera_center = matrix[:3, 3]
    rotation = matrix[:3, :3]
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    points = []
    for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        point = np.array([
            center[0] + dx * length / 2.0 * cosine
            - dy * width / 2.0 * sine,
            center[1] + dx * length / 2.0 * sine
            + dy * width / 2.0 * cosine,
            height,
        ])
        in_camera = rotation.T @ (point - camera_center)
        pixels, _ = cv2.projectPoints(
            in_camera.reshape(1, 3), np.zeros(3), np.zeros(3),
            camera.matrix, camera.distortion)
        points.append(pixels.reshape(2))
    image = cv2.imread(colour_image) if colour_image else None
    if image is None:
        image = np.zeros(
            (camera.height, camera.width, 3), dtype=np.uint8)
    cv2.polylines(
        image, [np.array(points, dtype=np.int32)], True, colour, 2)
    cv2.imwrite(preview, image)


def _summary(result, scale, scale_source, table_check, meta, args):
    processed_at = datetime.datetime.now(
        datetime.timezone.utc).isoformat()
    capture_stamp = meta.get('host_time') or processed_at
    payload = {
        'frame_id': 'depth_top_rectangle',
        'center_m': [float(value) for value in result.center_m],
        'transform': result.transform.tolist(),
        'yaw_deg': float(result.yaw_deg),
        'yaw_source': result.yaw_source,
        'wall_span_mm': float(result.wall_span_m * 1e3),
        'wall_rms_mm': float(result.wall_rms_m * 1e3),
        'edge_sides': int(result.edge_sides),
        'dimensions_m': [float(result.length_m), float(result.width_m)],
        'height_m': float(result.height_m),
        'height_spread_m': float(result.top_spread_m),
        'points': int(result.points),
        'top_points': int(result.top_points),
        'fill': float(result.fill),
        'boundary_rms_mm': float(result.boundary_rms_m * 1e3),
        'depth_scale': float(scale),
        'depth_scale_source': scale_source,
        'resolution': [int(result.resolution[0]), int(result.resolution[1])],
        'source': {
            'depth': os.path.basename(args.depth),
            'meta': os.path.basename(args.meta),
            'serial': meta.get('serial'),
            'sdk': meta.get('sdk'),
            'align_mode': meta.get('align_mode'),
            'depth_profile': meta.get('depth_profile'),
            'colour_profile': meta.get('color_profile'),
        },
        'stamp': capture_stamp,
        'processed_at': processed_at,
    }
    if result.table is not None:
        payload['table'] = {
            'offset_mm': float(result.table.offset_mm),
            'slope_x_mm_per_m': float(result.table.slope_x_mm_per_m),
            'slope_y_mm_per_m': float(result.table.slope_y_mm_per_m),
            'tilt_deg': float(result.table.tilt_deg),
            'rms_mm': float(result.table.rms_m * 1e3),
            'points': int(result.table.points),
        }
    if result.top_plane is not None:
        payload['top_plane'] = {
            'offset_mm': float(result.top_plane.offset_mm),
            'slope_x_mm_per_m': float(result.top_plane.slope_x * 1e3),
            'slope_y_mm_per_m': float(result.top_plane.slope_y * 1e3),
            'tilt_deg': float(result.top_plane.tilt_deg),
            'rms_mm': float(result.top_plane.rms_mm),
            'inliers': int(result.top_plane.inliers),
            'points': int(result.top_plane.points),
        }
    if table_check is not None:
        estimate, fit = table_check
        payload['table_check'] = {
            'scale': float(estimate),
            'offset_mm': float(fit.offset_mm),
            'tilt_deg': float(fit.tilt_deg),
            'rms_mm': float(fit.rms_m * 1e3),
            'points': int(fit.points),
        }
    return payload


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--depth', required=True)
    parser.add_argument('--meta', required=True)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--depth-config', default=DEFAULT_DEPTH_CONFIG)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--scale', type=float, default=None)
    parser.add_argument('--auto-scale', action='store_true')
    parser.add_argument('--check-table', action='store_true')
    parser.add_argument('--roi', nargs=4, type=float, default=None,
                        metavar=('X0', 'X1', 'Y0', 'Y1'))
    parser.add_argument('--z-min', type=float, default=None)
    parser.add_argument('--z-max', type=float, default=None)
    parser.add_argument('--top-band', type=float, default=None)
    parser.add_argument('--min-points', type=int, default=None)
    parser.add_argument('--color', default=None,
                        help='colour PNG of the same frame (preview only)')
    parser.add_argument('--preview', default=None)
    parser.add_argument(
        '--no-view-bias', action='store_true',
        help='emit the raw detector pose without the registered view_bias '
             '(calibration and evidence reproduction only)')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    depth_config = _load_depth_config(args.depth_config)
    meta = _load_meta(args.meta)
    try:
        camera = DepthCamera.from_mapping(
            meta['rgb_intrinsic'], meta.get('rgb_distortion'))
    except KeyError as error:
        raise SystemExit(
            'meta is missing {}'.format(error))
    transform = _load_camera_transform(args.config, args.frame)
    depth_m = _load_depth(args.depth)
    scale, scale_source = _resolve_scale(args, meta, depth_config)

    detector = depth_config.get('detector') or {}
    roi = args.roi if args.roi is not None else None
    if roi is None:
        roi_config = depth_config.get('roi') or {}
        if roi_config:
            roi = (
                float(roi_config['x_range_m'][0]),
                float(roi_config['x_range_m'][1]),
                float(roi_config['y_range_m'][0]),
                float(roi_config['y_range_m'][1]),
            )

    table_check = None
    if args.check_table or args.auto_scale:
        check = depth_config.get('table_check') or {}
        try:
            table_check = estimate_depth_scale(
                depth_m, camera, transform,
                x_range=tuple(check.get('x_range_m', (0.05, 0.55))),
                y_range=tuple(check.get('y_range_m', (-0.30, 0.30))))
        except DepthTargetError as error:
            raise SystemExit('table check failed: {}'.format(error))
        if args.auto_scale:
            scale = table_check[0]
            scale_source = 'table-check'

    try:
        result = detect_depth_target(
            depth_m, camera, transform,
            roi=roi,
            scale=scale,
            z_min_m=args.z_min if args.z_min is not None
            else float(detector.get('z_min_m', 0.004)),
            z_max_m=args.z_max if args.z_max is not None
            else float(detector.get('z_max_m', 0.15)),
            top_band_m=args.top_band if args.top_band is not None
            else float(detector.get('top_band_m', 0.010)),
            min_points=args.min_points if args.min_points is not None
            else int(detector.get('min_points', 200)),
            min_bottom_m=float(detector.get('min_bottom_m', 0.030)),
        )
    except DepthTargetError as error:
        raise SystemExit('no depth target: {}'.format(error))

    payload = _summary(result, scale, scale_source, table_check, meta, args)
    if not args.no_view_bias:
        payload = apply_view_bias(
            load_cell_frame(args.config), args.frame, payload)
    if args.preview:
        _project(args.preview, camera, transform, result.center_m,
                 result.yaw_rad, result.length_m, result.width_m,
                 result.height_m, (0, 255, 0), args.color)
    if args.json:
        print(json.dumps(payload, indent=1))
    else:
        print('target centre (cell)  {:.4f} {:.4f} {:.4f} m'.format(
            *result.center_m))
        print('yaw / size / height   {:.2f} deg  {:.1f} x {:.1f} mm  {:.1f} mm'
              .format(result.yaw_deg, result.length_m * 1e3,
                      result.width_m * 1e3, result.height_m * 1e3))
        print('top face              {} points, fill {:.2f}, boundary RMS '
              '{:.1f} mm'.format(result.top_points, result.fill,
                                 result.boundary_rms_m * 1e3))
        print('depth scale           {:.6f} m/unit ({})'.format(
            scale, scale_source))
        if result.table is not None:
            print('table                 offset {:.1f} mm, tilt {:.2f} deg, '
                  'RMS {:.1f} mm'.format(
                      result.table.offset_mm, result.table.tilt_deg,
                      result.table.rms_m * 1e3))
        if table_check is not None:
            estimate, fit = table_check
            print('table check           scale {:.6f}, offset {:.1f} mm, '
                  'tilt {:.2f} deg, RMS {:.1f} mm'.format(
                      estimate, fit.offset_mm, fit.tilt_deg,
                      fit.rms_m * 1e3))
    return 0


if __name__ == '__main__':
    sys.exit(main())
