"""Dual-camera servo observations and fusion (top Gemini 335L + wrist 305).

The top camera is registered into the cell frame; the wrist camera is an
eye-in-hand tool (`T_cell_cam = T_cell_base @ FK(base -> flange) @
T_flange_cam`). Both producers return a `TargetObservation` in the cell frame
and are combined with the existing distance/role weighted `fuse_observations`.

This module is ROS-free. The image helpers use OpenCV and are exercised with
synthetic frames in `tests/test_servo_observation.py`; the live capture loop is
`scripts/live_fused_target.py`.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Iterable, Optional

import numpy as np

from .config import FusionConfig, load_camera_specs, load_fusion_config
from .known_rectangle import projection_homography
from .types import Phase, Role, TargetObservation
from .weighting import fuse_observations

SERVO_TARGET_SCHEMA = "jcheng.perception.servo_target.v1"
TRAY_LABEL = "tray"
TRAY_LENGTH_M = 0.128
TRAY_WIDTH_M = 0.086


class ServoObservationError(RuntimeError):
    """A view did not produce a plausible tray observation."""


def quaternion_from_yaw(yaw_rad: float) -> np.ndarray:
    """Return the yaw-only quaternion ``(x, y, z, w)``."""
    return np.array([0.0, 0.0, math.sin(yaw_rad / 2.0),
                     math.cos(yaw_rad / 2.0)])


def yaw_from_quaternion(quaternion) -> float:
    """Return the yaw of a quaternion ``(x, y, z, w)``."""
    x, y, z, w = np.asarray(quaternion, dtype=np.float64).reshape(4)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def align_long_axis(yaw_rad: float, hint_rad: float) -> float:
    """Return the rectangle axis closest to ``hint_rad``.

    A rectangular tray's yaw is defined modulo pi, while the edge vote is
    defined modulo 90 deg. Pick the candidate 90 deg away when it is the
    closer axis.
    """
    yaw = float(yaw_rad)
    difference = abs(((yaw - float(hint_rad) + math.pi / 2.0) % math.pi)
                     - math.pi / 2.0)
    return yaw + math.pi / 2.0 if difference > math.pi / 4.0 else yaw


def make_observation(
    *,
    camera_id: str,
    role: Role,
    position_m,
    yaw_rad: float,
    sigma_xy_m: float,
    sigma_z_m: float,
    capture_ns: int,
    frame_id_camera: str,
    detection_score: float = 0.9,
    depth_m: float = 0.5,
    occlusion_ratio: float = 0.0,
    received_ns: Optional[int] = None,
    orientation_sigma_rad: float = 0.02,
) -> TargetObservation:
    """Build one cell-frame observation with a diagonal covariance."""
    position = np.asarray(position_m, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(position)):
        raise ServoObservationError("observation position is not finite")
    covariance = np.diag([max(sigma_xy_m, 1e-4) ** 2,
                          max(sigma_xy_m, 1e-4) ** 2,
                          max(sigma_z_m, 1e-4) ** 2])
    return TargetObservation(
        camera_id=str(camera_id),
        role=role,
        label=TRAY_LABEL,
        class_id=0,
        capture_ns=int(capture_ns),
        received_ns=int(received_ns if received_ns is not None else capture_ns),
        frame_seq=0,
        frame_id_camera=str(frame_id_camera),
        detection_score=float(detection_score),
        keypoint_score=0.0,
        position_base=position,
        covariance_base=covariance,
        depth_m=float(depth_m),
        valid_depth_fraction=1.0,
        occlusion_ratio=float(occlusion_ratio),
        orientation_base=quaternion_from_yaw(float(yaw_rad)),
        orientation_sigma_rad=float(orientation_sigma_rad),
    )


def _tray_contours(color, roi_mask=None):
    import cv2

    if color is None or color.size == 0:
        raise ServoObservationError("empty colour frame")
    b, g, r = [color[:, :, index].astype(np.int16) for index in range(3)]
    # The white/translucent tray is bright and only slightly blue (B-R ~15);
    # the brown/black fixture is darker but much redder (B-R ~50), and the
    # tan table is bright with B-R ~0. The narrow band excludes both.
    mask = ((b > 160) & ((b - r) > 8) & ((b - r) < 35)
            & (b >= g - 10))
    mask = (mask.astype(np.uint8)) * 255
    if roi_mask is not None:
        mask = cv2.bitwise_and(mask, roi_mask)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    contours = [contour for contour in contours
                if cv2.contourArea(contour) >= 400.0]
    if not contours:
        raise ServoObservationError("no bluish-white tray in the frame")
    return sorted(contours, key=cv2.contourArea, reverse=True)


def _rect_pose_from_plane(contour, homography_inverse, *, min_side_m=0.05,
                          max_side_m=0.20):
    import cv2

    # Fit the rectangle on the cell plane, not in pixels: the oblique top view
    # can make the 86 mm width project longer than the 128 mm length, so a
    # pixel-space min-area rect would pick the wrong axis (a 90 deg yaw error).
    points = contour.reshape(-1, 2).astype(np.float64)
    query = np.column_stack(
        [points, np.ones(len(points))]) @ homography_inverse.T
    plane = (query[:, :2] / query[:, 2:3]).astype(np.float32)
    rect = cv2.minAreaRect(plane)
    box = cv2.boxPoints(rect).astype(np.float64)
    sides = [float(np.linalg.norm(box[index] - box[(index + 1) % 4]))
             for index in range(4)]
    long_side, short_side = max(sides), min(sides)
    if not (min_side_m <= short_side <= max_side_m
            and min_side_m <= long_side <= max_side_m):
        raise ServoObservationError(
            "tray footprint {:.1f} x {:.1f} mm is outside the window".format(
                long_side * 1e3, short_side * 1e3))
    index = int(np.argmax(sides))
    vector = box[(index + 1) % 4] - box[index]
    if vector[0] < 0:
        vector = -vector
    yaw = math.atan2(vector[1], vector[0])
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    center = np.asarray(rect[0], dtype=np.float64)
    return center, yaw, (long_side, short_side)


def _border_segment(start, end, image_shape, margin_px):
    """True when both endpoints of a run lie on the image border.

    A close wrist view crops the tray at the frame edge. The contour then runs
    along the border, and that run is not a tray edge: it must not vote.
    """
    height, width = image_shape[:2]
    margin = float(margin_px)

    def _on_border(point):
        x, y = float(point[0]), float(point[1])
        return (x <= margin or y <= margin
                or x >= width - 1.0 - margin
                or y >= height - 1.0 - margin)

    return _on_border(start) and _on_border(end)


def _tray_axis_yaw(contour, homography_inverse, *, epsilon_px=2.0,
                   min_segment_m=0.04, min_support_m=0.08,
                   max_deviation_deg=10.0, image_shape=None,
                   border_margin_px=2.0, known_width_m=None,
                   long_axis_hint_rad=None):
    """Estimate the tray's long-axis yaw from the visible partial contour.

    The min-area rectangle of a footprint whose far side is hidden by the
    gripper (or extended by a side-wall sliver) rotates towards the visible
    wedge. The tray's straight runs still fix the axis modulo 90 degrees; the
    longer cell-plane extent selects the long side.

    A cropped wrist view adds two problems: the contour runs along the image
    border (excluded via ``image_shape``/``border_margin_px``), and a visible
    band can be shorter than the 86 mm width, so "longer extent wins" would
    pick the short axis. ``known_width_m`` resolves that by keeping the axis
    whose perpendicular extent matches the tray width, and
    ``long_axis_hint_rad`` (e.g. the top view's yaw) resolves a remaining
    90 degree ambiguity directly. Raises :class:`ServoObservationError` when
    the visible edges are too short or do not agree on one axis.
    """
    import cv2

    polygon = cv2.approxPolyDP(contour, float(epsilon_px), True).reshape(-1, 2)
    query = np.column_stack(
        [polygon.astype(np.float64),
         np.ones(len(polygon))]) @ homography_inverse.T
    plane = query[:, :2] / query[:, 2:3]
    segments = []
    for index in range(len(plane)):
        delta = plane[(index + 1) % len(plane)] - plane[index]
        length = float(np.linalg.norm(delta))
        if length < min_segment_m:
            continue
        if (image_shape is not None and border_margin_px > 0
                and _border_segment(polygon[index],
                                    polygon[(index + 1) % len(polygon)],
                                    image_shape, border_margin_px)):
            continue
        segments.append((length, math.atan2(delta[1], delta[0])))
    if len(segments) < 2:
        raise ServoObservationError("too few straight tray edges")
    # Every rectangle edge is parallel to one of the two axes, so directions
    # vote with four-fold symmetry; the longer runs dominate.
    cosine = sum(length * length * math.cos(4.0 * angle)
                 for length, angle in segments)
    sine = sum(length * length * math.sin(4.0 * angle)
               for length, angle in segments)
    axis = math.atan2(sine, cosine) / 4.0
    points = contour.reshape(-1, 2).astype(np.float64)
    if image_shape is not None and border_margin_px > 0:
        # The border run also inflates the extent comparison; drop its points
        # from the plane cloud (the tray's cut ends stay within a pixel).
        height, width = image_shape[:2]
        margin = float(border_margin_px)
        keep = ((points[:, 0] > margin) & (points[:, 0] < width - 1.0 - margin)
                & (points[:, 1] > margin)
                & (points[:, 1] < height - 1.0 - margin))
        if np.count_nonzero(keep) >= 4:
            points = points[keep]
    query = np.column_stack(
        [points, np.ones(len(points))]) @ homography_inverse.T
    cell = query[:, :2] / query[:, 2:3]
    along = cell @ np.array([math.cos(axis), math.sin(axis)])
    across = cell @ np.array([-math.sin(axis), math.cos(axis)])
    along_extent = float(along.max() - along.min())
    across_extent = float(across.max() - across.min())
    if long_axis_hint_rad is not None:
        axis = align_long_axis(axis, long_axis_hint_rad)
    elif known_width_m is not None:
        # The pair of visible long sides is one tray width apart. A visible
        # band shorter than the width makes the plain extent comparison flip
        # the axis, so compare both candidates against the known width.
        width = float(known_width_m)
        if along_extent >= 0.9 * TRAY_LENGTH_M:
            pass
        elif across_extent >= 0.9 * TRAY_LENGTH_M:
            axis += math.pi / 2.0
        elif (abs(along_extent - width) + 0.005
                < abs(across_extent - width)):
            axis += math.pi / 2.0
    elif across_extent > along_extent:
        axis += math.pi / 2.0
    axis = (axis + math.pi / 2.0) % math.pi - math.pi / 2.0
    limit = math.radians(max_deviation_deg)
    support = sum(
        length for length, angle in segments
        if abs(((angle - axis + math.pi / 4.0) % (math.pi / 2.0))
               - math.pi / 4.0) <= limit)
    if support < min_support_m:
        raise ServoObservationError(
            "straight tray edges cover only {:.0f} mm".format(support * 1e3))
    return axis


def _top_candidate(image, homography, roi_cell, prior):
    """Return ``(best, last_error)`` for one ROI window.

    ``best`` is ``(score, centre, yaw, contour)`` or ``None``. ``prior`` is an
    optional cell-frame ``(x, y)``; it crops the window to the tray's reach so
    a touching white cable cannot merge the footprint.
    """
    import cv2

    inverse = np.linalg.inv(homography)
    x0, y0, x1, y1 = roi_cell
    if prior is not None:
        x0 = max(x0, float(prior[0]) - 0.09)
        x1 = min(x1, float(prior[0]) + 0.09)
        y0 = max(y0, float(prior[1]) - 0.09)
        y1 = min(y1, float(prior[1]) + 0.09)
    if x1 <= x0 or y1 <= y0:
        return None, ServoObservationError("empty prior window")
    window = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    query = np.column_stack([window, np.ones(4)]) @ homography.T
    pixels = query[:, :2] / query[:, 2:3]
    roi_mask = np.zeros(image.shape[:2], np.uint8)
    cv2.fillPoly(roi_mask, [pixels.astype(np.int32)], 255)
    best = None
    last_error = None
    try:
        candidates = _tray_contours(image, roi_mask)
    except ServoObservationError as error:
        return None, error
    for candidate in candidates:
        try:
            center, yaw, sides = _rect_pose_from_plane(candidate, inverse)
        except ServoObservationError as error:
            last_error = error
            continue
        score = abs(sides[0] - TRAY_LENGTH_M) + abs(sides[1] - TRAY_WIDTH_M)
        if prior is not None:
            score += float(np.linalg.norm(center - prior))
        if best is None or score < best[0]:
            best = (score, center, yaw, candidate)
    return best, last_error


def top_observation(
    color,
    *,
    camera_matrix,
    distortion,
    cell_from_camera,
    height_m: float,
    camera_id: str = "top_335l",
    capture_ns: int = 0,
    roi_cell=(0.05, -0.15, 0.45, 0.15),
    position_prior=None,
) -> TargetObservation:
    """Measure the tray top face in the cell frame from the top colour frame.

    The target is the flat tray top at ``height_m``; the top view is the coarse
    producer, so its covariance is wider than the wrist's. ``roi_cell`` is the
    cell working window (x0, y0, x1, y1) that excludes the background/floor.
    ``position_prior`` is an optional cell-frame (x, y) hint: a same-sized
    white connector or cable can score better on the nominal footprint alone,
    so the candidate nearest the hint (the wrist view or the last target) wins
    and the mask window is cropped to the tray's reach around that hint.
    """
    import cv2

    if color is None or color.size == 0:
        raise ServoObservationError("empty top colour frame")
    image = cv2.undistort(color, np.asarray(camera_matrix, dtype=np.float64),
                          np.asarray(distortion, dtype=np.float64).reshape(1, -1))
    homography = projection_homography(
        np.asarray(camera_matrix, dtype=np.float64),
        np.asarray(cell_from_camera, dtype=np.float64), float(height_m))
    # A white cable/connector touching the tray merges into one contour and
    # can push it past the 200 mm footprint window, so the prior crops the
    # window to the tray's reach. A stale prior must not starve the detector:
    # when it is more than the crop radius away (a re-placed or fast-moved
    # tray) the full working window is retried.
    prior = (None if position_prior is None else
             np.asarray(position_prior, dtype=np.float64).reshape(-1)[:2])
    best, last_error = _top_candidate(image, homography, roi_cell, prior)
    if best is None and prior is not None:
        best, last_error = _top_candidate(image, homography, roi_cell, None)
    if best is None:
        raise ServoObservationError(
            "no plausible top tray footprint ({})".format(last_error))
    _, center, yaw, contour = best
    # The gripper hides the far rim, so the min-area rectangle is biased
    # towards the visible wedge. When enough straight tray edges survive,
    # follow their long axis instead (modulo 90 deg, longer extent wins).
    orientation_sigma = 0.15
    try:
        axis_yaw = _tray_axis_yaw(
            contour, np.linalg.inv(homography), image_shape=image.shape,
            known_width_m=TRAY_WIDTH_M)
        deviation = abs(((axis_yaw - yaw + math.pi / 2.0) % math.pi)
                        - math.pi / 2.0)
        if deviation <= math.radians(30.0):
            yaw = axis_yaw
            orientation_sigma = 0.06
    except ServoObservationError:
        pass
    position = np.array([center[0], center[1], float(height_m)])
    return make_observation(
        camera_id=camera_id,
        role=Role.EXTERNAL,
        position_m=position,
        yaw_rad=yaw,
        sigma_xy_m=0.004,
        sigma_z_m=0.005,
        capture_ns=capture_ns,
        frame_id_camera="camera_color_optical_frame",
        detection_score=0.8,
        depth_m=float(np.linalg.norm(position - np.asarray(
            cell_from_camera, dtype=np.float64)[:3, 3])),
        orientation_sigma_rad=orientation_sigma,
    )


def _inset_grid(pixels, steps: int, inset: float = 0.06):
    """Yield an inset ``steps x steps`` grid of an undistorted corner quad."""
    corners = np.asarray(pixels, dtype=np.float64).reshape(4, 2)
    span = 1.0 - 2.0 * inset
    for i in range(steps):
        u = inset + span * i / (steps - 1)
        for j in range(steps):
            v = inset + span * j / (steps - 1)
            yield ((1 - u) * (1 - v) * corners[0] + u * (1 - v) * corners[1]
                   + u * v * corners[2] + (1 - u) * v * corners[3])


def _sample_corner_depth(depth, u, v, depth_scale_m: float) -> float:
    """Median depth of a 5x5 patch around one corner, or NaN when unusable.

    A corner outside the image is not a measurement. The patch is clamped to
    the frame explicitly: Python's negative slicing made a corner at y < 0
    read almost a whole column (``depth[0:-k]``). The Orbbec invalid sentinel
    (65535) and zeros are dropped, not treated as far-away depth.
    """
    height, width = depth.shape[:2]
    x = int(round(u))
    y = int(round(v))
    if not (0 <= x < width and 0 <= y < height):
        return float('nan')
    patch = depth[max(0, y - 2):min(height, y + 3),
                  max(0, x - 2):min(width, x + 3)]
    valid = patch[np.isfinite(patch) & (patch > 0) & (patch < 65535)]
    if valid.size == 0:
        return float('nan')
    return float(np.median(valid)) * float(depth_scale_m)


def _plane_corners(points, homography_inverse) -> np.ndarray:
    """Back-project undistorted pixel corners onto the ``height_m`` plane."""
    query = np.column_stack(
        [np.asarray(points, dtype=np.float64),
         np.ones(len(points))]) @ np.asarray(
             homography_inverse, dtype=np.float64).T
    return query[:, :2] / query[:, 2:3]


def wrist_observation(
    color,
    depth,
    *,
    camera_matrix,
    distortion,
    cell_from_camera,
    depth_scale_m: float,
    height_m: float,
    camera_id: str = "wrist_305",
    capture_ns: int = 0,
    min_depth_m: float = 0.08,
    max_depth_m: float = 0.60,
    long_axis_hint_rad=None,
) -> TargetObservation:
    """Measure the tray top face from the wrist colour+depth frame.

    The depth is registered to the colour grid (`D2C_SW`). Four min-area-rect
    corners are sampled; if the depth is missing at a corner the cell-plane
    homography at ``height_m`` is used as a fallback and the covariance is
    widened. The rectangle yaw itself is fitted on the cell plane, where the
    pixel-space rect cannot confuse the 128 mm length with the 86 mm width.
    ``long_axis_hint_rad`` (the top view's yaw) resolves the 90 degree
    ambiguity of a cropped close view. The camera pose must already be the
    live ``T_cell_cam`` from FK + hand-eye.
    """
    import cv2

    if color is None or color.size == 0:
        raise ServoObservationError("empty wrist colour frame")
    if depth is None or depth.size == 0:
        raise ServoObservationError("empty wrist depth frame")
    contour = _tray_contours(color)[0]
    rect = cv2.minAreaRect(contour)
    box = cv2.boxPoints(rect).astype(np.float64)
    matrix = np.asarray(camera_matrix, dtype=np.float64)
    distortion = np.asarray(distortion, dtype=np.float64).reshape(1, -1)
    # The depth is aligned to the raw colour grid; undistort the sample
    # coordinates with the same distortion model instead of warping the depth.
    points = cv2.undistortPoints(
        box.reshape(-1, 1, 2), matrix, distortion).reshape(-1, 2)
    scaled = np.column_stack([points, np.ones(len(points))]) @ matrix.T
    pixels = scaled[:, :2]

    transform = np.asarray(cell_from_camera, dtype=np.float64)
    height = float(height_m)

    def _cell_point(u, v, z):
        cam = np.array([(u - matrix[0, 2]) * z / matrix[0, 0],
                        (v - matrix[1, 2]) * z / matrix[1, 1], z])
        return transform[:3, :3] @ cam + transform[:3, 3]

    # A reagent tray is a grid: a corner sample can land on a cell floor or a
    # wall while the geometry needs the tray-top plane. Sample a symmetric
    # inset grid inside the rectangle, keep the points that agree with the
    # tray-top height and fit that plane; the min-area-rect corners are then
    # projected onto it along their rays. Only when too few samples agree
    # (gripper or a hole dominating the view) does the monocular homography
    # fallback run.
    samples = []
    for u, v in _inset_grid(pixels, 7, inset=0.06):
        z = _sample_corner_depth(depth, u, v, depth_scale_m)
        if math.isfinite(z):
            samples.append((u, v, z, _cell_point(u, v, z)))
    inliers = [sample for sample in samples
               if abs(sample[3][2] - height) <= 0.03]
    plane = None
    if len(inliers) >= 8:
        design = np.array([[sample[3][0], sample[3][1], 1.0]
                           for sample in inliers])
        try:
            coeffs, *_ = np.linalg.lstsq(
                design, np.array([sample[3][2] for sample in inliers]),
                rcond=None)
        except np.linalg.LinAlgError:
            coeffs = None
        if coeffs is not None and abs(float(coeffs[2]) - height) <= 0.05:
            plane = coeffs
    fallback = plane is None
    cell = None
    if not fallback:
        camera = transform[:3, 3]
        cells = []
        for u, v in pixels:
            ray = transform[:3, :3] @ np.array([
                (u - matrix[0, 2]) / matrix[0, 0],
                (v - matrix[1, 2]) / matrix[1, 1], 1.0])
            a, b, c = plane
            denominator = ray[2] - a * ray[0] - b * ray[1]
            if abs(denominator) < 1e-9:
                cells = None
                break
            scale = ((a * camera[0] + b * camera[1] + c - camera[2])
                     / denominator)
            if not (0.05 <= scale <= 1.0):
                cells = None
                break
            cells.append(camera + scale * ray)
        if cells is None:
            fallback = True
        else:
            cell = np.asarray(cells, dtype=np.float64)
            center = cell.mean(axis=0)
            depth_m = float(np.median([sample[2] for sample in inliers]))
            sigma_xy = 0.002 + 0.0015 * depth_m
            sigma_z = 0.002 + 0.01 * depth_m
    if fallback:
        homography = projection_homography(matrix, np.asarray(
            cell_from_camera, dtype=np.float64), float(height_m))
        # The homography assumes undistorted normalized coordinates (the top
        # view undistorts first); the raw min-area-rect corners would bias the
        # fallback by the distortion.
        cell = _plane_corners(pixels, np.linalg.inv(homography))
        center = cell.mean(axis=0)
        center = np.array([center[0], center[1], float(height_m)])
        sigma_xy = 0.006
        sigma_z = 0.006
        depth_m = float(np.linalg.norm(
            center - np.asarray(cell_from_camera, dtype=np.float64)[:3, 3]))
    sides = [float(np.linalg.norm(cell[index] - cell[(index + 1) % 4]))
             for index in range(4)]
    index = int(np.argmax(sides))
    vector = cell[(index + 1) % 4] - cell[index]
    if vector[0] < 0:
        vector = -vector
    yaw = math.atan2(vector[1], vector[0])
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    # The pixel-space min-area rect is ambiguous under an oblique view: the
    # short side can project longer, and per-corner depth can flip which side
    # is longest. Take the yaw from the plane rectangle's long axis instead;
    # the depth path still supplies the fine position.
    orientation_sigma = 0.03
    homography = projection_homography(
        matrix, np.asarray(cell_from_camera, dtype=np.float64),
        float(height_m))
    try:
        _, plane_yaw, _ = _rect_pose_from_plane(
            contour, np.linalg.inv(homography),
            min_side_m=0.04, max_side_m=0.25)
        yaw = plane_yaw
    except ServoObservationError:
        pass
    # A close wrist view can crop the tray at the image border and leave a
    # visible band shorter than the 86 mm width; the plane rectangle then
    # flips by 90 degrees. Vote the straight visible edges on the cell plane
    # (border runs excluded) and resolve the long axis with the known width
    # or the top view's yaw.
    try:
        yaw = _tray_axis_yaw(
            contour, np.linalg.inv(homography), image_shape=color.shape,
            known_width_m=TRAY_WIDTH_M,
            long_axis_hint_rad=long_axis_hint_rad,
            min_segment_m=0.03, min_support_m=0.06)
        orientation_sigma = 0.02
    except ServoObservationError:
        pass
    position = np.array([center[0], center[1], center[2]])
    sides = [float(np.linalg.norm(cell[index] - cell[(index + 1) % 4]))
             for index in range(4)]
    if not (0.04 <= min(sides) <= 0.22 and 0.04 <= max(sides) <= 0.25):
        raise ServoObservationError(
            "wrist footprint {:.1f} x {:.1f} mm is outside the window".format(
                max(sides) * 1e3, min(sides) * 1e3))
    if not (-0.05 <= position[0] <= 0.60
            and -0.40 <= position[1] <= 0.40
            and -0.05 <= position[2] <= 0.50):
        raise ServoObservationError(
            "wrist target ({:.3f}, {:.3f}, {:.3f}) is outside the cell "
            "window".format(*position))
    return make_observation(
        camera_id=camera_id,
        role=Role.WRIST,
        position_m=position,
        yaw_rad=yaw,
        sigma_xy_m=sigma_xy,
        sigma_z_m=sigma_z,
        capture_ns=capture_ns,
        frame_id_camera="wrist_camera_color_optical_frame",
        detection_score=0.6 if fallback else 0.9,
        depth_m=depth_m,
        occlusion_ratio=0.0 if not fallback else 0.4,
        orientation_sigma_rad=orientation_sigma,
    )


def load_servo_configs(path):
    """Load one YAML with a ``cameras`` mapping plus flat fusion keys."""
    specs = load_camera_specs(path)
    fusion = load_fusion_config(path)
    return specs, fusion


def fuse_servo_target(observations: Iterable[TargetObservation], specs,
                      fusion: FusionConfig, *, phase: Phase = Phase.FINE,
                      frame_seq: int = 0,
                      max_position_disagreement_m: float = 0.03,
                      max_yaw_disagreement_rad: float = math.radians(15.0)
                      ) -> Optional[dict]:
    """Fuse the views and return a ``servo_target.v1`` payload.

    Two views that disagree by more than the tolerance are rejected: a bad
    wrist pose must not be blended into the servo target.
    """
    observations = list(observations)
    if not observations:
        return None
    for first_index, first in enumerate(observations):
        for second in observations[first_index + 1:]:
            distance = float(np.linalg.norm(
                first.position_base - second.position_base))
            yaw_first = yaw_from_quaternion(first.orientation_base)
            yaw_second = yaw_from_quaternion(second.orientation_base)
            # The fused target is a rectangular tray: the per-view rectangle
            # yaw is normalised to [-90, 90] deg, but the wrist hand-eye/cell
            # transform can add a pi flip. Compare the long axis modulo pi.
            yaw_error = abs(
                ((yaw_first - yaw_second + math.pi / 2.0) % math.pi)
                - math.pi / 2.0)
            if (distance > max_position_disagreement_m
                    or yaw_error > max_yaw_disagreement_rad):
                raise ServoObservationError(
                    "views disagree by {:.3f} m / {:.1f} deg".format(
                        distance, math.degrees(yaw_error)))
    fused = fuse_observations(observations, phase, specs, fusion)
    if fused is None:
        return None
    # The tray is a rectangle: its yaw is defined modulo pi. Prefer the
    # external/coarse view's yaw (the top sees the whole rectangle) and
    # normalise it; the wrist contributes the fine position.
    external = [
        observation for observation in observations
        if observation.role == Role.EXTERNAL
        and observation.orientation_base is not None
    ]
    if external:
        yaw = yaw_from_quaternion(external[0].orientation_base)
    elif fused.orientation_base is None:
        yaw = 0.0
    else:
        yaw = yaw_from_quaternion(fused.orientation_base)
    yaw = ((yaw + math.pi / 2.0) % math.pi) - math.pi / 2.0
    return {
        "schema": SERVO_TARGET_SCHEMA,
        "frame": fusion.target_frame,
        "position": [float(value) for value in fused.position_base],
        "yaw_deg": math.degrees(yaw),
        "covariance": [[float(value) for value in row]
                       for row in fused.covariance_base],
        "confidence": float(fused.confidence),
        "weights": {key: float(value) for key, value in fused.weights.items()},
        "sources": list(fused.sources),
        "depths": {key: float(value) for key, value in fused.depths.items()},
        "stamp_ns": int(fused.stamp_ns),
        "phase": phase.name,
        "frame_seq": int(frame_seq),
        "observations": [
            {
                "camera_id": observation.camera_id,
                "role": observation.role.value,
                "position": [float(value)
                             for value in observation.position_base],
                "yaw_deg": math.degrees(yaw_from_quaternion(
                    observation.orientation_base)),
                "detection_score": float(observation.detection_score),
                "depth_m": float(observation.depth_m),
            }
            for observation in observations
        ],
    }
