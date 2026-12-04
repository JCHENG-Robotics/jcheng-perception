#!/usr/bin/env python3
"""Measure the place slot from a seated-tray top-camera image.

The black place fixture is a poor known-rectangle target: its outer contour is
convex and it has no usable inner pocket edge. The tray is a snug fit, so a
seated tray is the measurement aid. Four edges are fitted at their own height:

* the near short side: the inner edge of the black strip at ``--rim-z``;
* the far short side and the two long sides: the tray top-face edges at
  ``--top-z`` (the pocket walls, because the tray is a snug fit).

The known ``--length`` x ``--width`` pocket then gives the slot centre and yaw.
The result is a ``jcheng.cell_target.slot_measurement.v1`` payload accepted by
``jcheng-system``'s ``target_source.load_target(path, 'colour')`` and by
``grasp_mve.py --place-target``.

Offline only: no camera, no robot, no DDS. The image is an SDK-by-serial
capture (``depth_capture.py``); do not feed a ``/dev/video*`` BA81 raw frame.

Example:

    python3 scripts/slot_target.py \
      --image evidence/slot_target_20261201/color.png \
      --meta evidence/slot_target_20261201/meta.json \
      --out /tmp/place_slot.json --preview /tmp/slot_overlay.png
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
CORE = REPO_ROOT / 'ros2_ws' / 'src' / 'jcheng_perception_core'
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    projection_homography,
)

SCHEMA = 'jcheng.cell_target.slot_measurement.v1'
DEFAULT_CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
DEFAULT_INTRINSICS = (
    REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
    / 'top_intrinsics_result.json')
DEFAULT_LENGTH_M = 0.128
DEFAULT_WIDTH_M = 0.086
DEFAULT_RIM_Z_M = 0.0048
DEFAULT_TOP_Z_M = 0.017
DEFAULT_ROI = (0.145, 0.290, -0.060, 0.075)
DEFAULT_LIMIT_ROI = (0.10, 0.33, -0.09, 0.11)


class SlotMeasurementError(RuntimeError):
    """The image or the fit does not support a trustworthy slot pose."""


def _as_homography_pixels(points):
    points = np.asarray(points, dtype=np.float64)
    return np.column_stack([points, np.ones(len(points))])


def project(cell_xy, homography):
    """Project cell-plane points at one height to pixels."""
    query = _as_homography_pixels(cell_xy) @ homography.T
    return query[:, :2] / query[:, 2:3]


def backproject(pixels, inverse):
    """Back-project pixels to the cell plane at the homography's height."""
    query = _as_homography_pixels(pixels) @ inverse.T
    return query[:, :2] / query[:, 2:3]


def fit_line(points, direction_hint):
    """Robust 2-D line fit; returns point, direction, RMS, max and inliers."""
    points = np.asarray(points, dtype=np.float64)
    if len(points) < 3:
        raise SlotMeasurementError('a line needs at least 3 points')
    keep = np.ones(len(points), dtype=bool)
    for _ in range(6):
        current = points[keep]
        if len(current) < 3:
            raise SlotMeasurementError('a line lost too many points')
        mean = current.mean(axis=0)
        _, _, vectors = np.linalg.svd(current - mean)
        direction = vectors[0]
        normal = np.array([-direction[1], direction[0]])
        residual = (current - mean) @ normal
        median = float(np.median(residual))
        mad = float(np.median(np.abs(residual - median)))
        if mad <= 1e-12:
            break
        selected = np.abs(residual - median) < 2.5 * 1.4826 * mad
        if selected.all():
            break
        indices = np.flatnonzero(keep)
        keep = np.zeros(len(points), dtype=bool)
        keep[indices[selected]] = True
    current = points[keep]
    mean = current.mean(axis=0)
    _, _, vectors = np.linalg.svd(current - mean)
    direction = vectors[0]
    if np.dot(direction, direction_hint) < 0:
        direction = -direction
    direction /= np.linalg.norm(direction)
    normal = np.array([-direction[1], direction[0]])
    residual = (current - mean) @ normal
    return (mean, direction, float(np.sqrt(np.mean(residual ** 2))),
            float(np.max(np.abs(residual))), int(keep.sum()))


def side_lines(contour):
    """Split a contour into min-area-rect sides and collect their points."""
    import cv2

    rect = cv2.minAreaRect(contour)
    box = cv2.boxPoints(rect).astype(np.float64)
    center = box.mean(axis=0)
    angles = np.arctan2(box[:, 1] - center[1], box[:, 0] - center[0])
    box = box[np.argsort(angles)]
    sides = []
    for index in range(4):
        first = box[index]
        second = box[(index + 1) % 4]
        direction = second - first
        length = float(np.linalg.norm(direction))
        if length <= 0.0:
            sides.append((first, second, np.array([1.0, 0.0]),
                          np.empty((0, 2), dtype=np.float32)))
            continue
        direction /= length
        normal = np.array([-direction[1], direction[0]])
        offset = contour - first
        projection = offset @ direction
        distance = np.abs(offset @ normal)
        selected = ((distance < 6.0)
                    & (projection > 2.0)
                    & (projection < length - 2.0))
        sides.append((first, second, direction, contour[selected]))
    return rect, box, sides


def _near_edge_points(gray, bounds, rim_gray, rim_z_inverse):
    """Fit the black strip's inner edge (the near short side) at rim height."""
    x0, y0, x1, y1 = bounds
    dark = (gray < rim_gray).astype(np.uint8) * 255
    dark[:y0, :] = 0
    dark[y1:, :] = 0
    dark[:, :x0] = 0
    dark[:, x1:] = 0
    import cv2

    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    if not contours:
        raise SlotMeasurementError('no black strip found')
    dark_contour = max(contours, key=cv2.contourArea)
    dbx, dby, dbw, dbh = cv2.boundingRect(dark_contour)
    near_points = []
    for x in range(dbx + 2, dbx + dbw - 2):
        column = np.flatnonzero(dark[dby:dby + dbh, x])
        if len(column) < 2:
            continue
        runs = []
        start = previous = column[0]
        for value in column[1:]:
            if value != previous + 1:
                runs.append((start, previous))
                start = value
            previous = value
        runs.append((start, previous))
        start, end = max(runs, key=lambda run: run[1])
        # The near rim is a short vertical run at the image-bottom side of the
        # strip; reject the long side walls and the far tab.
        if 1 <= end - start <= 12 and end >= dbh * 0.55:
            near_points.append([x, dby + start])
    if len(near_points) < 20:
        raise SlotMeasurementError(
            'too few near-edge samples ({}); check the ROI and the rim '
            'threshold'.format(len(near_points)))
    near_cell = backproject(np.array(near_points, dtype=np.float64),
                            rim_z_inverse)
    return fit_line(near_cell, np.array([1.0, 0.0]))


def slot_from_edges(near_point, long_sides, short_sides, *, length, width,
                    width_midline=None):
    """Recover the slot centre/yaw from the near, long and far lines.

    ``long_sides`` and ``short_sides`` are dicts with ``point`` and
    ``direction`` (both in the cell plane). The near line is the black rim's
    inner edge. The pocket centre is half the known length from the near line
    and at the midpoint of the two long sides.

    ``width_midline`` (optional, cell plane) is a point on the pocket's
    transverse midline, taken from the seated tray's silhouette.  It matters
    because the tray is a snug 128 x 86 mm fit: the two long walls are exactly
    ``width`` apart, so when one fitted side slips onto an inner feature the
    free midpoint inherits half of that slip.  With ``width_midline`` the
    transverse centre comes from the (symmetric) silhouette midline and the
    fitted lines only contribute their direction; the free offsets are still
    reported, as a fit diagnostic.
    """
    if len(long_sides) != 2:
        raise SlotMeasurementError(
            'expected two long sides, got {}'.format(len(long_sides)))
    if not short_sides:
        raise SlotMeasurementError('no short side for the far pocket wall')
    long_directions = []
    for side in long_sides:
        direction = np.asarray(side['direction'], dtype=np.float64).copy()
        norm = float(np.linalg.norm(direction))
        if norm <= 0.0:
            raise SlotMeasurementError('a long side has no direction')
        direction /= norm
        if direction[0] < 0:
            direction = -direction
        long_directions.append(direction)
    long_dir = np.mean(long_directions, axis=0)
    norm = float(np.linalg.norm(long_dir))
    if norm <= 0.0:
        raise SlotMeasurementError('the long-side directions cancel out')
    long_dir /= norm
    short_dir = np.array([-long_dir[1], long_dir[0]])
    if short_dir[0] < 0:
        short_dir = -short_dir

    offsets = sorted(float(np.dot(side['point'] - near_point, short_dir))
                     for side in long_sides)
    width_measured = abs(offsets[1] - offsets[0])
    free_center_offset = (offsets[0] + offsets[1]) / 2.0
    width_pair_bias = 0.0
    if width_midline is not None:
        width_center_offset = float(np.dot(
            np.asarray(width_midline, dtype=np.float64) - near_point, short_dir))
        width_pair_bias = width_center_offset - free_center_offset
        width_used = float(width)
    else:
        width_center_offset = free_center_offset
        width_used = width_measured
    far_short = min(short_sides, key=lambda side:
                    float(np.dot(side['point'] - near_point, long_dir)))
    far_offset = float(np.dot(far_short['point'] - near_point, long_dir))
    length_measured = abs(far_offset)

    center = (near_point
              + long_dir * (-length / 2.0)
              + short_dir * width_center_offset)
    yaw = math.atan2(long_dir[1], long_dir[0])
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    return {
        'center': center,
        'yaw_rad': yaw,
        'long_direction': long_dir,
        'short_direction': short_dir,
        'far_short': far_short,
        'length_measured_m': length_measured,
        'width_measured_m': width_measured,
        'width_used_m': width_used,
        'width_pair_bias_m': width_pair_bias,
    }


def measure_slot(image, *, camera_matrix, distortion, cell_from_camera,
                 roi=DEFAULT_ROI, rim_z=DEFAULT_RIM_Z_M,
                 top_z=DEFAULT_TOP_Z_M, length=DEFAULT_LENGTH_M,
                 width=DEFAULT_WIDTH_M, tray_threshold=15, rim_gray=95,
                 max_line_rms_m=0.002, min_inliers=8,
                 max_size_error_m=0.015, limit_roi=DEFAULT_LIMIT_ROI,
                 return_overlay=False):
    """Measure the seated-tray slot pose from a BGR image.

    Returns the payload dict; when ``return_overlay`` is true, returns
    ``(payload, overlay_bgr)``.
    """
    import cv2

    if image is None or image.size == 0:
        raise SlotMeasurementError('empty image')
    image = cv2.undistort(image, camera_matrix, distortion)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    h_rim = projection_homography(camera_matrix, cell_from_camera, rim_z)
    h_top = projection_homography(camera_matrix, cell_from_camera, top_z)
    h_rim_inv = np.linalg.inv(h_rim)
    h_top_inv = np.linalg.inv(h_top)

    x0_cell, x1_cell, y0_cell, y1_cell = roi
    window = np.array([[x0_cell, y0_cell], [x1_cell, y0_cell],
                       [x1_cell, y1_cell], [x0_cell, y1_cell]])
    pixel_corners = project(window, h_top)
    x0 = max(0, int(math.floor(pixel_corners[:, 0].min())) - 4)
    y0 = max(0, int(math.floor(pixel_corners[:, 1].min())) - 4)
    x1 = min(image.shape[1], int(math.ceil(pixel_corners[:, 0].max())) + 4)
    y1 = min(image.shape[0], int(math.ceil(pixel_corners[:, 1].max())) + 4)

    # White/bluish tray top against the tan wood; the black strip is excluded
    # by the colour test, and the cell ROI excludes the keyboard/bench.
    b, g, r = [image[:, :, i].astype(np.int16) for i in range(3)]
    mask = ((b - r) > tray_threshold) & (b >= g - 10) & (b > 110)
    mask[:y0, :] = False
    mask[y1:, :] = False
    mask[:, :x0] = False
    mask[:, x1:] = False
    mask = (mask.astype(np.uint8)) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    if not contours:
        raise SlotMeasurementError('no tray mask in the ROI')
    contour = max(contours, key=cv2.contourArea).reshape(-1, 2).astype(np.float32)

    rect, _, sides = side_lines(contour)
    fitted = []
    for first, second, direction, points in sides:
        if len(points) < min_inliers:
            fitted.append(None)
            continue
        cell_points = backproject(points, h_top_inv)
        cell_first = backproject(first.reshape(1, 2), h_top_inv)[0]
        cell_second = backproject(second.reshape(1, 2), h_top_inv)[0]
        hint = cell_second - cell_first
        norm = float(np.linalg.norm(hint))
        if norm <= 0.0:
            fitted.append(None)
            continue
        hint /= norm
        point, line_dir, rms, maximum, inliers = fit_line(cell_points, hint)
        angle = abs(math.degrees(math.atan2(line_dir[1], line_dir[0])))
        angle = min(angle, 180.0 - angle)
        fitted.append({
            'point': point, 'direction': line_dir, 'rms': rms,
            'max': maximum, 'inliers': inliers,
            'kind': 'long' if angle < 45.0 else 'short',
            'first': cell_first, 'second': cell_second,
        })

    longs = [side for side in fitted if side and side['kind'] == 'long']
    shorts = [side for side in fitted if side and side['kind'] == 'short']
    if len(longs) < 2 or len(shorts) < 1:
        raise SlotMeasurementError(
            'side classification failed: {} long, {} short'.format(
                len(longs), len(shorts)))
    for side in longs + shorts:
        if side['inliers'] < min_inliers:
            raise SlotMeasurementError(
                'a {} side has only {} inliers'.format(
                    side['kind'], side['inliers']))
        if side['rms'] > max_line_rms_m:
            raise SlotMeasurementError(
                'a {} side RMS {:.2f} mm exceeds {:.2f} mm'.format(
                    side['kind'], side['rms'] * 1e3, max_line_rms_m * 1e3))

    near_point, near_dir, near_rms, near_max, near_inliers = (
        _near_edge_points(gray, (x0, y0, x1, y1), rim_gray, h_rim_inv))
    if near_inliers < min_inliers or near_rms > max_line_rms_m:
        raise SlotMeasurementError(
            'near rim fit is weak (inliers {}, RMS {:.2f} mm)'.format(
                near_inliers, near_rms * 1e3))

    geometry = slot_from_edges(near_point, longs, shorts,
                               length=length, width=width,
                               width_midline=backproject(
                                   np.asarray([rect[0]], dtype=np.float64),
                                   h_rim_inv)[0])
    center = geometry['center']
    yaw = geometry['yaw_rad']
    far_short = geometry['far_short']
    length_measured = geometry['length_measured_m']
    width_measured = geometry['width_measured_m']
    width_pair_bias = geometry['width_pair_bias_m']

    if abs(length_measured - length) > max_size_error_m:
        raise SlotMeasurementError(
            'measured length {:.1f} mm differs from {:.1f} mm by more than '
            '{:.1f} mm'.format(length_measured * 1e3, length * 1e3,
                               max_size_error_m * 1e3))
    if abs(width_measured - width) > max_size_error_m:
        raise SlotMeasurementError(
            'measured width {:.1f} mm differs from {:.1f} mm by more than '
            '{:.1f} mm'.format(width_measured * 1e3, width * 1e3,
                               max_size_error_m * 1e3))
    # The transverse centre now comes from the tray silhouette midline, so a
    # large disagreement between that midline and the free long-side pair means
    # at least one long side slipped onto an inner feature: fail closed.
    if abs(width_pair_bias) > max_size_error_m:
        raise SlotMeasurementError(
            'long-side pair is {:+.1f} mm off the tray midline'.format(
                width_pair_bias * 1e3))
    x_min, x_max, y_min, y_max = limit_roi
    if not (x_min <= center[0] <= x_max and y_min <= center[1] <= y_max):
        raise SlotMeasurementError(
            'slot centre ({:.4f}, {:.4f}) is outside the cell window '
            'x {}..{} y {}..{}'.format(center[0], center[1], x_min, x_max,
                                       y_min, y_max))

    c, s = math.cos(yaw), math.sin(yaw)
    payload = {
        'schema': SCHEMA,
        'frame': 'cell',
        'center_m': [float(center[0]), float(center[1]), float(rim_z)],
        'yaw_deg': float(math.degrees(yaw)),
        'transform': [
            [c, -s, 0.0, float(center[0])],
            [s, c, 0.0, float(center[1])],
            [0.0, 0.0, 1.0, float(rim_z)],
            [0.0, 0.0, 0.0, 1.0],
        ],
        'length_m': float(length),
        'width_m': float(width),
        'height_m': float(rim_z),
        'measured_length_mm': float(length_measured * 1e3),
        'measured_width_mm': float(width_measured * 1e3),
        'width_used_mm': float(width * 1e3),
        'long_pair_bias_mm': float(width_pair_bias * 1e3),
        'line_fit': {
            'near_rms_mm': near_rms * 1e3,
            'near_max_mm': near_max * 1e3,
            'near_inliers': int(near_inliers),
            'long_sides': [
                {'rms_mm': side['rms'] * 1e3,
                 'max_mm': side['max'] * 1e3,
                 'inliers': int(side['inliers'])}
                for side in longs],
            'far_short': {'rms_mm': far_short['rms'] * 1e3,
                          'max_mm': far_short['max'] * 1e3,
                          'inliers': int(far_short['inliers'])},
        },
        'source': ('seated tray: black near rim + tray top-face sides, '
                   'known {}x{} mm pocket'.format(
                       int(round(length * 1e3)), int(round(width * 1e3)))),
        'tray_mask_area_px': float(cv2.contourArea(contour.reshape(-1, 1, 2))),
        'roi_cell_m': [float(value) for value in roi],
        'rim_z_m': float(rim_z),
        'top_z_m': float(top_z),
    }

    overlay = None
    if return_overlay:
        overlay = image.copy()
        rect_cell = np.array([
            [-length / 2, -width / 2], [length / 2, -width / 2],
            [length / 2, width / 2], [-length / 2, width / 2]])
        rect_cell = rect_cell @ np.array([[c, -s], [s, c]]).T + center
        cv2.polylines(overlay, [project(rect_cell, h_rim).astype(np.int32)],
                      True, (0, 255, 0), 1)
        for side in longs:
            ts = np.linspace(-0.08, 0.08, 20)
            line = side['point'] + np.outer(ts, side['direction'])
            cv2.polylines(overlay, [project(line, h_top).astype(np.int32)],
                          False, (255, 0, 0), 1)
        ts = np.linspace(-0.08, 0.08, 20)
        line = near_point + np.outer(ts, near_dir)
        cv2.polylines(overlay, [project(line, h_rim).astype(np.int32)],
                      False, (0, 0, 255), 1)
        line = far_short['point'] + np.outer(ts, far_short['direction'])
        cv2.polylines(overlay, [project(line, h_top).astype(np.int32)],
                      False, (0, 165, 255), 1)
    return (payload, overlay) if return_overlay else payload


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _load_intrinsics(path):
    payload = json.loads(Path(path).read_text(encoding='utf-8'))
    camera_matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    return camera_matrix, distortion


def _capture_meta(path):
    if path is None:
        return None
    payload = json.loads(Path(path).read_text(encoding='utf-8'))
    keys = ('serial', 'device_name', 'sdk', 'firmware', 'connection',
            'depth_profile', 'color_profile', 'align_mode',
            'depth_scale_reported_mm', 'depth_scale', 'host_time')
    return {key: payload.get(key) for key in keys if key in payload}


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--image', required=True,
                        help='seated-tray top-camera image (SDK capture)')
    parser.add_argument('--meta', default=None,
                        help='optional depth_capture meta.json for provenance')
    parser.add_argument('--config', default=str(DEFAULT_CONFIG))
    parser.add_argument('--intrinsics', default=str(DEFAULT_INTRINSICS))
    parser.add_argument('--roi', type=float, nargs=4,
                        default=list(DEFAULT_ROI),
                        metavar=('X0', 'X1', 'Y0', 'Y1'),
                        help='cell-plane window around the fixture (m)')
    parser.add_argument('--limit-roi', type=float, nargs=4,
                        default=list(DEFAULT_LIMIT_ROI),
                        metavar=('X0', 'X1', 'Y0', 'Y1'),
                        help='fail-closed window for the measured centre (m)')
    parser.add_argument('--rim-z', type=float, default=DEFAULT_RIM_Z_M)
    parser.add_argument('--top-z', type=float, default=DEFAULT_TOP_Z_M)
    parser.add_argument('--length', type=float, default=DEFAULT_LENGTH_M)
    parser.add_argument('--width', type=float, default=DEFAULT_WIDTH_M)
    parser.add_argument('--tray-threshold', type=int, default=15,
                        help='b - r threshold for the tray mask')
    parser.add_argument('--rim-gray', type=int, default=95,
                        help='gray threshold for the black near strip')
    parser.add_argument('--max-line-rms-mm', type=float, default=2.0)
    parser.add_argument('--min-inliers', type=int, default=8)
    parser.add_argument('--max-size-error-mm', type=float, default=15.0)
    parser.add_argument('--out', default=None,
                        help='write the payload JSON to this path')
    parser.add_argument('--preview', default=None,
                        help='write an overlay PNG to this path')
    parser.add_argument('--json', action='store_true',
                        help='print the payload JSON to stdout')
    args = parser.parse_args(argv)

    import cv2

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read image {}'.format(args.image))
    camera_matrix, distortion = _load_intrinsics(args.intrinsics)
    cell_from_camera = transform_between(
        load_cell_frame(args.config), 'cell', 'camera_color_optical_frame')
    try:
        payload, overlay = measure_slot(
            image, camera_matrix=camera_matrix, distortion=distortion,
            cell_from_camera=cell_from_camera, roi=tuple(args.roi),
            rim_z=args.rim_z, top_z=args.top_z, length=args.length,
            width=args.width, tray_threshold=args.tray_threshold,
            rim_gray=args.rim_gray,
            max_line_rms_m=args.max_line_rms_mm * 1e-3,
            min_inliers=args.min_inliers,
            max_size_error_m=args.max_size_error_mm * 1e-3,
            limit_roi=tuple(args.limit_roi), return_overlay=True)
    except SlotMeasurementError as error:
        raise SystemExit('slot measurement rejected: {}'.format(error))
    payload.update({
        'stamp': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'algorithm': 'jcheng-perception slot_target.py v1',
        'image': {
            'path': str(Path(args.image).name),
            'sha256': _sha256(args.image),
            'size_px': [int(image.shape[1]), int(image.shape[0])],
        },
        'capture_meta': _capture_meta(args.meta),
        'config': str(Path(args.config).name),
        'intrinsics': str(Path(args.intrinsics).name),
    })
    text = json.dumps(payload, indent=2)
    if args.out:
        Path(args.out).write_text(text + '\n', encoding='utf-8')
    if args.preview and overlay is not None:
        cv2.imwrite(args.preview, overlay)
    if args.json or not args.out:
        print(text)
    else:
        print('wrote {} (centre {:.5f}, {:.5f}) yaw {:.3f} deg'.format(
            args.out, payload['center_m'][0], payload['center_m'][1],
            payload['yaw_deg']))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
