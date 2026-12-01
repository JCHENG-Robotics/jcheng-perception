#!/usr/bin/env python3
"""Report a planar target in the cell frame from the top camera.

The top camera is a calibrated pinhole (Gemini 335L UVC, 640x480 MJPG). This
tool detects the 11x8 / 17 mm chessboard, removes its lens distortion, solves
the board pose with the registered ``cell -> camera`` transform and prints the
board centre in the cell frame. It opens a camera or an image, never the arm.

Offline (no device):
    python3 scripts/cell_target.py --image evidence/.../top_flat_extrinsic2.png

Live (camera only, no motion):
    python3 scripts/cell_target.py --device /dev/video6 --frames 20

On the two-Orbbec host use the SDK capture instead: ``depth_capture.py
--serial CP2C8630023G`` writes ``color.png``; pass it to ``--image``. The
335L colour can enumerate as a BA81 raw V4L2 node (``/dev/video10``) and
``cv2.VideoCapture`` then returns a mosaic.

The board frame origin is the centre of the inner-corner grid on the board's
top face (z=9 mm above the table when the board lies flat), with +z pointing
up. The centre is what the transport client consumes; a chessboard's in-plane
yaw is only defined up to the board symmetry, so use an asymmetric marker
(ArUco) when the object yaw matters.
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
from jcheng_perception_core.target_pose import (  # noqa: E402
    TargetPoseError,
    planar_target,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_FRAME = 'camera_color_optical_frame'


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, (width, height))``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    resolution = tuple(int(value) for value in payload['resolution'])
    return matrix, distortion, resolution


def _load_camera_transform(path, frame):
    """Return the registered cell-from-camera transform."""
    try:
        registry = load_cell_frame(path)
        return transform_between(registry, 'cell', frame)
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> {}: {}'.format(frame, error))


def _object_points(pattern, square_m):
    """Return the inner-corner grid centred on the board frame (z=0).

    Rows run from the top of the image as OpenCV detects them; the object y
    axis is flipped so a board lying flat on the table has its +z normal
    pointing up, toward the camera.
    """
    columns, rows = pattern
    return np.array([
        [(column - (columns - 1) / 2.0) * square_m,
         -(row - (rows - 1) / 2.0) * square_m,
         0.0]
        for row in range(rows)
        for column in range(columns)
    ])


def _detect(gray, pattern):
    """Return the inner corners as an Nx2 array, or None."""
    import cv2

    columns, rows = pattern
    found, corners = cv2.findChessboardCornersSB(
        gray, (columns, rows),
        flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not found:
        found, corners = cv2.findChessboardCorners(
            gray, (columns, rows),
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                        100, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                       criteria)
    if not found:
        return None
    return corners.reshape(-1, 2).astype(np.float64)


def _solve(corners, camera_matrix, distortion, transform, points):
    """Undistort the corners and solve the board pose in the cell frame."""
    import cv2

    undistorted = cv2.undistortPoints(
        corners.reshape(-1, 1, 2), camera_matrix, distortion,
        P=camera_matrix).reshape(-1, 2)
    return planar_target(points, undistorted, camera_matrix, transform)


def _image_frames(args):
    """Yield one decoded frame from an image file."""
    import cv2

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read image: {}'.format(args.image))
    yield image


def _camera_frames(args):
    """Yield up to ``--frames`` frames from a V4L2 device."""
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


def _summary(results):
    """Return the median pose and the centre spread."""
    centres = np.array([result.center_m for result in results])
    median = np.median(centres, axis=0)
    spreads = np.linalg.norm(centres - median, axis=1) * 1e3
    residuals = np.array([result.reprojection_rms_px for result in results])
    best = int(np.argmin(residuals))
    return {
        'samples': len(results),
        'center_m': median.tolist(),
        'spread_p95_mm': float(np.percentile(spreads, 95)),
        'spread_max_mm': float(spreads.max()),
        'reprojection_rms_px': float(residuals[best]),
        'transform': results[best].transform.tolist(),
    }


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--pattern', default='11x8',
                        help='inner corners as COLUMNSxROWS')
    parser.add_argument('--square-m', type=float, default=0.017)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', help='offline image file')
    source.add_argument(
        '--device',
        help='single-camera V4L2 device, e.g. /dev/video6; on the two-Orbbec '
             'host capture with depth_capture.py --serial and use --image')
    parser.add_argument('--frames', type=int, default=15,
                        help='live frames to solve (default 15)')
    parser.add_argument('--json', action='store_true')
    parser.add_argument('--expected', nargs=3, type=float, default=None,
                        metavar=('X', 'Y', 'Z'),
                        help='expected board centre in the cell frame')
    args = parser.parse_args(argv)

    try:
        columns, rows = (int(value) for value in args.pattern.lower().split('x'))
    except ValueError:
        parser.error('--pattern must look like 11x8')
    if columns < 3 or rows < 3:
        parser.error('--pattern must be at least 3x3')
    if args.frames < 1:
        parser.error('--frames must be positive')

    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    transform = _load_camera_transform(args.config, args.frame)
    points = _object_points((columns, rows), args.square_m)

    import cv2

    frames = _image_frames(args) if args.image else _camera_frames(args)
    results = []
    board = (columns, rows)
    for frame in frames:
        if (frame.shape[1], frame.shape[0]) != resolution:
            print('frame is {}x{}, intrinsics are {}x{}'.format(
                frame.shape[1], frame.shape[0], *resolution), file=sys.stderr)
            return 1
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = _detect(gray, board)
        if corners is None:
            continue
        try:
            results.append(
                _solve(corners, camera_matrix, distortion, transform, points))
        except TargetPoseError as error:
            print('skipping frame: {}'.format(error), file=sys.stderr)
    if not results:
        print('no frame produced a full {}x{} board'.format(*board),
              file=sys.stderr)
        return 1

    summary = _summary(results)
    summary['frame_id'] = 'board'
    summary['stamp'] = datetime.datetime.now(
        datetime.timezone.utc).isoformat()
    if args.expected is not None:
        summary['expected_m'] = args.expected
        summary['error_mm'] = float(
            np.linalg.norm(np.array(summary['center_m'])
                           - np.array(args.expected)) * 1e3)
    if args.json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        print('board centre (cell, m): {}'.format(
            ', '.join('{:.4f}'.format(value)
                      for value in summary['center_m'])))
        print('samples: {}  spread p95 {:.2f} mm  max {:.2f} mm'.format(
            summary['samples'], summary['spread_p95_mm'],
            summary['spread_max_mm']))
        print('reprojection RMS: {:.3f} px'.format(
            summary['reprojection_rms_px']))
        if args.expected is not None:
            print('expected error: {:.2f} mm'.format(summary['error_mm']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
