#!/usr/bin/env python3
"""Measure every frame in a depth capture and report its repeatability.

The input is a capture directory written by ``scripts/depth_capture.py``:
``depth_frames.npy`` (N frames, uint16 raw units), ``meta.json`` and, to
render an overlay, ``color.png``. Every frame goes through the same
``jcheng_perception_core.depth_target`` measurement as the CLI, so the
summary is the frame-to-frame noise of the production path.

Offline (no device):
    python3 scripts/depth_repeatability.py \
      --capture ~/depth_captures/20261201_tray --json

The output reports per-frame centres, yaw, size, height and yaw source plus
the mean/std/range summary; ``--out`` writes it to a file and ``--plot``
renders the last frame (depth preview and the measured rectangle on the
colour image when one is available). No arm command is involved.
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
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.depth_target import (  # noqa: E402
    DepthCamera,
    DepthTargetError,
    detect_depth_target,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_DEPTH_CONFIG = os.path.join(
    ROOT, 'config', 'cell_piper_x_depth.yaml')
DEFAULT_FRAME = 'camera_color_optical_frame'


def _load_config(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


def _load_json(path):
    with open(path, encoding='utf-8') as handle:
        return json.load(handle)


def _options(depth_config, args):
    detector = depth_config.get('detector') or {}
    roi_config = depth_config.get('roi') or {}
    roi = None
    if roi_config:
        roi = (
            float(roi_config['x_range_m'][0]),
            float(roi_config['x_range_m'][1]),
            float(roi_config['y_range_m'][0]),
            float(roi_config['y_range_m'][1]),
        )
    return {
        'roi': args.roi if args.roi is not None else roi,
        'z_min_m': float(detector.get('z_min_m', 0.004)),
        'z_max_m': float(detector.get('z_max_m', 0.15)),
        'top_band_m': float(detector.get('top_band_m', 0.010)),
        'min_points': int(detector.get('min_points', 200)),
        'min_bottom_m': float(detector.get('min_bottom_m', 0.030)),
    }


def _summary(values):
    array = np.asarray(values, dtype=np.float64)
    return {
        'mean': float(array.mean()),
        'std': float(array.std(ddof=1)) if len(array) > 1 else 0.0,
        'min': float(array.min()),
        'max': float(array.max()),
        'range': float(array.max() - array.min()),
    }


def _frame_result(result):
    return {
        'center_m': [float(value) for value in result.center_m],
        'yaw_deg': float(result.yaw_deg),
        'yaw_source': result.yaw_source,
        'dimensions_m': [float(result.length_m), float(result.width_m)],
        'height_m': float(result.height_m),
        'fill': float(result.fill),
        'boundary_rms_mm': float(result.boundary_rms_m * 1e3),
        'wall_span_mm': float(result.wall_span_m * 1e3),
        'wall_rms_mm': float(result.wall_rms_m * 1e3),
        'edge_sides': int(result.edge_sides),
        'top_plane_tilt_deg': None if result.top_plane is None
        else float(result.top_plane.tilt_deg),
        'top_plane_rms_mm': None if result.top_plane is None
        else float(result.top_plane.rms_mm),
    }


def _plot(capture, camera, cell_from_camera, scale, result, path):
    """Render the depth preview and, with a colour frame, the overlay."""
    import cv2

    depth = np.load(os.path.join(capture, 'depth_frames.npy'))[-1]
    depth_m = depth.astype(np.float64) / 1000.0 * scale
    valid = np.isfinite(depth_m) & (depth_m > 0.10) & (depth_m < 3.0)
    preview = np.zeros((*depth_m.shape, 3), dtype=np.uint8)
    if valid.any():
        low, high = np.percentile(depth_m[valid], [2, 98])
        scaled = np.clip(
            (depth_m - low) / max(high - low, 1e-6), 0.0, 1.0)
        preview[valid] = cv2.applyColorMap(
            (scaled[valid] * 255.0).astype(np.uint8).reshape(-1, 1),
            cv2.COLORMAP_TURBO).reshape(-1, 3)
    preview_path = '{}_depth.png'.format(os.path.splitext(path)[0])
    cv2.imwrite(preview_path, preview)

    colour_path = os.path.join(capture, 'color.png')
    if not os.path.exists(colour_path):
        return
    image = cv2.imread(colour_path)
    if image is None:
        return
    rotation = np.asarray(cell_from_camera, dtype=np.float64)[:3, :3]
    origin = np.asarray(cell_from_camera, dtype=np.float64)[:3, 3]
    yaw = result.yaw_rad
    cosine, sine = math.cos(yaw), math.sin(yaw)
    corners = []
    for along, across in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        point = np.array([
            result.center_m[0]
            + along * result.length_m / 2.0 * cosine
            - across * result.width_m / 2.0 * sine,
            result.center_m[1]
            + along * result.length_m / 2.0 * sine
            + across * result.width_m / 2.0 * cosine,
            result.height_m,
        ])
        in_camera = rotation.T @ (point - origin)
        pixels, _ = cv2.projectPoints(
            in_camera.reshape(1, 3), np.zeros(3), np.zeros(3),
            camera.matrix, camera.distortion)
        corners.append(pixels.reshape(2))
    cv2.polylines(
        image, [np.array(corners, dtype=np.int32)], True, (0, 255, 0), 2)
    # Keep the evidence to the table: crop the top of the frame, which can
    # contain people and the arm base.
    crop = int(image.shape[0] * 0.30)
    cv2.imwrite(path, image[crop:])


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--capture', required=True)
    parser.add_argument('--meta', default=None,
                        help='defaults to <capture>/meta.json')
    parser.add_argument('--frames', default=None,
                        help='defaults to <capture>/depth_frames.npy')
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--depth-config', default=DEFAULT_DEPTH_CONFIG)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--scale', type=float, default=None)
    parser.add_argument('--roi', nargs=4, type=float, default=None,
                        metavar=('X0', 'X1', 'Y0', 'Y1'))
    parser.add_argument('--capture-label', default=None,
                        help='name recorded in the JSON (default: basename)')
    parser.add_argument('--json', action='store_true')
    parser.add_argument('--out', default=None)
    parser.add_argument('--plot', default=None,
                        help='write the last-frame preview to this path')
    args = parser.parse_args(argv)

    meta_path = args.meta or os.path.join(args.capture, 'meta.json')
    meta = _load_json(meta_path)
    depth_config = _load_config(args.depth_config)
    camera = DepthCamera.from_mapping(
        meta['rgb_intrinsic'], meta.get('rgb_distortion'))
    cell_from_camera = transform_between(
        load_cell_frame(args.config), 'cell', args.frame)
    scale = args.scale
    if scale is None:
        scale = meta.get('depth_scale')
    if scale is None:
        scale = (depth_config.get('camera') or {}).get('depth_scale', 1.0)
    scale = float(scale)

    frames_path = args.frames or os.path.join(
        args.capture, 'depth_frames.npy')
    frames = np.load(frames_path)
    if frames.ndim == 2:
        frames = frames[None, ...]
    options = _options(depth_config, args)
    results = []
    for index, frame in enumerate(frames):
        try:
            result = detect_depth_target(
                frame.astype(np.float64) / 1000.0, camera,
                cell_from_camera, scale=scale, **options)
        except DepthTargetError as error:
            results.append({'frame': index, 'error': str(error)})
            continue
        entry = _frame_result(result)
        entry['frame'] = index
        results.append(entry)

    valid = [entry for entry in results if 'error' not in entry]
    centers = np.array([entry['center_m'] for entry in valid])
    dimensions = np.array([entry['dimensions_m'] for entry in valid])
    payload = {
        'capture': args.capture_label or os.path.basename(
            os.path.normpath(args.capture)),
        'frames': int(len(frames)),
        'measured': int(len(valid)),
        'scale': scale,
        'yaw_source': sorted({entry['yaw_source'] for entry in valid}),
        'summary': {
            'yaw_deg': _summary([entry['yaw_deg'] for entry in valid]),
            'center_x_mm': _summary(centers[:, 0] * 1e3),
            'center_y_mm': _summary(centers[:, 1] * 1e3),
            'center_z_mm': _summary(centers[:, 2] * 1e3),
            'length_mm': _summary(dimensions[:, 0] * 1e3),
            'width_mm': _summary(dimensions[:, 1] * 1e3),
            'height_mm': _summary(
                [entry['height_m'] * 1e3 for entry in valid]),
            'fill': _summary([entry['fill'] for entry in valid]),
            'wall_span_mm': _summary(
                [entry['wall_span_mm'] for entry in valid]),
        },
        'stamp': datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        'results': results,
    }
    if args.plot:
        last = [entry for entry in results if 'error' not in entry]
        if last:
            result = detect_depth_target(
                frames[-1].astype(np.float64) / 1000.0, camera,
                cell_from_camera, scale=scale, **options)
            _plot(args.capture, camera, cell_from_camera, scale, result,
                  args.plot)
    text = json.dumps(payload, indent=1)
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            handle.write(text + '\n')
    if args.json:
        print(text)
    else:
        summary = payload['summary']
        print('frames measured      {} / {}'.format(
            payload['measured'], payload['frames']))
        print('yaw                  {:.2f} deg std, range {:.2f}'.format(
            summary['yaw_deg']['std'], summary['yaw_deg']['range']))
        print('centre x / y         {:.2f} / {:.2f} mm std'.format(
            summary['center_x_mm']['std'], summary['center_y_mm']['std']))
        print('length / width       {:.1f} x {:.1f} mm (std {:.1f} / {:.1f})'
              .format(summary['length_mm']['mean'],
                      summary['width_mm']['mean'],
                      summary['length_mm']['std'],
                      summary['width_mm']['std']))
        print('yaw source           {}'.format(', '.join(payload['yaw_source'])))
    return 0 if len(valid) == len(frames) else 1


if __name__ == '__main__':
    sys.exit(main())
