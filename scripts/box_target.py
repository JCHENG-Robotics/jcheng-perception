#!/usr/bin/env python3
"""Measure the known 128 x 86 mm tray in the cell frame from the top camera.

The tray pose is a local refinement around an operator-supplied seed, not a
whole-scene search. The two top-face edges that border the table are fitted and
intersected; the known rectangle then gives the top-face centre and yaw. The
output JSON is compatible with ``jcheng_system_core.transport.CellTarget``
(``center_m``, ``transform``, ``stamp``) and adds the detection quality fields.

Offline (no device):
    python3 scripts/box_target.py --image evidence/.../top_box_1201.png \
      --expected 0.2094 0.1288 1.48 --json

Live (camera only, no arm motion):
    python3 scripts/box_target.py --device /dev/video6 --frames 10 \
      --expected 0.2094 0.1288 1.48 --json

The seed is in cell metres and degrees; ``yaw`` is the tray long-axis yaw in
the cell frame. The tray top is at ``--height`` (default 0.017 m). The camera
image is undistorted with the registered intrinsics before detection. The
stamp is the processing time, not the camera capture time.
"""

import argparse
import datetime
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.cell_frame import (  # noqa: E402
    CellFrameError,
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    RectangleError,
    detect_known_rectangle,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_FRAME = 'camera_color_optical_frame'
DEFAULT_LENGTH_M = 0.128
DEFAULT_WIDTH_M = 0.086
DEFAULT_HEIGHT_M = 0.017


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, (width, height))``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    resolution = tuple(int(value) for value in payload['resolution'])
    return matrix, distortion, resolution


def _load_camera_transform(path, frame):
    try:
        registry = load_cell_frame(path)
        return transform_between(registry, 'cell', frame)
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> {}: {}'.format(frame, error))


def _image_frames(args):
    import cv2

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read image: {}'.format(args.image))
    yield image


def _camera_frames(args):
    import cv2

    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        raise SystemExit('cannot open {}'.format(args.device))
    try:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        read = 0
        while read < args.frames:
            ok, frame = capture.read()
            if not ok:
                continue
            read += 1
            yield frame
    finally:
        capture.release()


def _result_summary(results, seed, resolution):
    centres = np.array([result.center_m for result in results])
    middle = np.median(centres, axis=0)
    spreads = np.linalg.norm(centres - middle, axis=1) * 1e3
    best = min(
        results,
        key=lambda result: max(edge.max_m for edge in result.edges))
    return {
        'frame_id': 'known_rectangle',
        'center_m': best.center_m.tolist(),
        'transform': best.transform.tolist(),
        'yaw_deg': float(np.degrees(best.yaw_rad)),
        'dimensions_m': [best.length_m, best.width_m],
        'height_m': best.height_m,
        'samples': len(results),
        'spread_p95_mm': float(np.percentile(spreads, 95)),
        'spread_max_mm': float(spreads.max()),
        'reprojection_rms_px': float(best.reprojection_rms_px),
        'edge_rms_mm': float(max(edge.rms_m for edge in best.edges) * 1e3),
        'edge_max_mm': float(max(edge.max_m for edge in best.edges) * 1e3),
        'inliers': [edge.inliers for edge in best.edges],
        'seed_m': [float(seed[0]), float(seed[1])],
        'seed_yaw_deg': float(seed[2]),
        'seed_shift_mm': float(best.seed_shift_m * 1e3),
        'seed_yaw_shift_deg': float(np.degrees(best.seed_yaw_shift_rad)),
        'resolution': list(resolution),
        'stamp': datetime.datetime.now(datetime.timezone.utc).isoformat(),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', help='offline image file')
    source.add_argument('--device', help='V4L2 device, e.g. /dev/video6')
    parser.add_argument('--frames', type=int, default=10,
                        help='live frames to measure (default 10)')
    parser.add_argument('--expected', nargs=3, type=float, required=True,
                        metavar=('X', 'Y', 'YAW_DEG'),
                        help='operator seed in the cell frame')
    parser.add_argument('--length', type=float, default=DEFAULT_LENGTH_M)
    parser.add_argument('--width', type=float, default=DEFAULT_WIDTH_M)
    parser.add_argument('--height', type=float, default=DEFAULT_HEIGHT_M)
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--samples', type=int, default=64)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    if args.frames < 1:
        parser.error('--frames must be positive')
    if args.length <= 0 or args.width <= 0:
        parser.error('--length and --width must be positive')
    if args.height < 0:
        parser.error('--height must be non-negative')

    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    transform = _load_camera_transform(args.config, args.frame)
    expected_yaw = np.radians(args.expected[2])

    import cv2

    frames = _image_frames(args) if args.image else _camera_frames(args)
    results = []
    for frame in frames:
        if (frame.shape[1], frame.shape[0]) != resolution:
            print('frame is {}x{}, intrinsics are {}x{}'.format(
                frame.shape[1], frame.shape[0], *resolution), file=sys.stderr)
            return 1
        undistorted = cv2.undistort(frame, camera_matrix, distortion)
        gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
        try:
            result = detect_known_rectangle(
                gray,
                camera_matrix,
                transform,
                (args.expected[0], args.expected[1]),
                expected_yaw,
                args.length,
                args.width,
                args.height,
                search_px=args.search_px,
                samples=args.samples,
            )
        except RectangleError as error:
            print('skipping frame: {}'.format(error), file=sys.stderr)
            continue
        results.append(result)
    if not results:
        print('no frame produced a known-rectangle measurement',
              file=sys.stderr)
        return 1

    summary = _result_summary(results, args.expected, resolution)
    if args.json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        print('tray centre (cell, m): {}'.format(
            ', '.join('{:.4f}'.format(value)
                      for value in summary['center_m'])))
        print('yaw: {:.2f} deg  spread p95 {:.2f} mm  samples {}'.format(
            summary['yaw_deg'], summary['spread_p95_mm'],
            summary['samples']))
        print('edge rms {:.2f} mm / max {:.2f} mm  reprojection {:.2f} px'.format(
            summary['edge_rms_mm'], summary['edge_max_mm'],
            summary['reprojection_rms_px']))
        print('seed shift {:.2f} mm / {:.2f} deg'.format(
            summary['seed_shift_mm'], summary['seed_yaw_shift_deg']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
