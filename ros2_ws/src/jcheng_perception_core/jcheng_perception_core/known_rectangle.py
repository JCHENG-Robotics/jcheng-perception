"""Known-rectangle pose from two top-face edges (cell frame, ROS-free core).

The detector refines an operator-supplied approximate pose of a flat rectangle
(the 128 x 86 mm reagent tray) from one undistorted top-camera image. It fits
the two top-face edges that border the table, intersects them, and applies the
known length and width to recover the top-face centre and yaw in the cell
frame.

The seed is part of the contract: this is a local refinement around an
approximate pose, not a whole-scene object search. A result whose centre or
yaw moves further than the configured bounds is rejected rather than returned.
The operator CLI (`scripts/box_target.py`) adds an optional whole-table coarse
search that calls this function once per candidate; the seed contract applies
to each candidate and the final result still passes these gates.

Geometry: the rectangle frame origin is the top-face centre; +x runs along the
length (128 mm), +y along the width (86 mm), +z is the table normal. The two
observed edges are the far ``-x`` edge (at ``-length/2``) and the right ``+y``
edge (at ``+width/2``); their intersection is the ``(-length/2, +width/2)``
corner. The cell frame is the measured fixed-cell frame (+x forward, +y left,
+z up, table z = 0).

No OpenCV is imported by this module: the image is expected to be already
undistorted, and sampling uses bilinear interpolation in numpy. The CLI owns
decoding and undistortion.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np


class RectangleError(ValueError):
    """Raised when the rectangle cannot be measured from the image."""


@dataclasses.dataclass(frozen=True)
class EdgeFit:
    """A robust line fit of one top-face edge in the cell plane."""

    point_m: np.ndarray
    direction: np.ndarray
    inliers: int
    rms_m: float
    max_m: float
    gradient: float
    reprojection_rms_px: float


@dataclasses.dataclass(frozen=True)
class RectangleTarget:
    """A measured rectangle pose in the cell frame."""

    center_m: np.ndarray
    yaw_rad: float
    transform: np.ndarray
    length_m: float
    width_m: float
    height_m: float
    corner_m: np.ndarray
    edges: tuple[EdgeFit, EdgeFit]
    samples: int
    reprojection_rms_px: float
    seed_shift_m: float
    seed_yaw_shift_rad: float

    @property
    def yaw_deg(self) -> float:
        return math.degrees(self.yaw_rad)

    def corners_m(self) -> np.ndarray:
        """Return the four top-face corners as ``(4, 3)`` in cell frame."""
        u = self.transform[:3, 0]
        v = self.transform[:3, 1]
        center = self.center_m
        half_l = self.length_m / 2.0
        half_w = self.width_m / 2.0
        return np.array([
            center - half_l * u - half_w * v,
            center - half_l * u + half_w * v,
            center + half_l * u + half_w * v,
            center + half_l * u - half_w * v,
        ])


def _as_matrix(value, shape, name):
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != shape:
        raise RectangleError('{} must have shape {}'.format(name, shape))
    if not np.all(np.isfinite(matrix)):
        raise RectangleError('{} must be finite'.format(name))
    return matrix


def _as_point(value, name):
    point = np.asarray(value, dtype=np.float64).reshape(-1)
    if point.size not in (2, 3):
        raise RectangleError('{} must have 2 or 3 values'.format(name))
    if not np.all(np.isfinite(point)):
        raise RectangleError('{} must be finite'.format(name))
    return point


def _wrap_half_pi(angle):
    """Wrap an angle to ``[-pi/2, pi/2)`` (a rectangle has 180 deg symmetry)."""
    return (angle + math.pi / 2.0) % math.pi - math.pi / 2.0


def angle_between_vectors(first, second):
    """Return the unsigned angle between two 2-D unit vectors, in radians."""
    first = np.asarray(first, dtype=np.float64)
    second = np.asarray(second, dtype=np.float64)
    cosine = float(np.dot(first, second) / (
        np.linalg.norm(first) * np.linalg.norm(second)))
    return math.acos(max(-1.0, min(1.0, cosine)))


def rectangle_rotation(yaw_rad):
    """Return the cell-from-rectangle rotation for a top-face yaw."""
    cosine, sine = math.cos(yaw_rad), math.sin(yaw_rad)
    return np.array([
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ])


def rectangle_corners(center_m, yaw_rad, length_m, width_m):
    """Return BL, BR, FR, FL top-face corners for a rectangle pose.

    BL is ``(-L/2, -W/2)``, BR is ``(-L/2, +W/2)``, FR is ``(+L/2, +W/2)``
    and FL is ``(+L/2, -W/2)`` in the rectangle frame.
    """
    center = _as_point(center_m, 'center_m')
    rotation = rectangle_rotation(yaw_rad)
    u = rotation[:2, 0]
    v = rotation[:2, 1]
    center_xy = center[:2]
    half_l = length_m / 2.0
    half_w = width_m / 2.0
    return np.array([
        center_xy - half_l * u - half_w * v,
        center_xy - half_l * u + half_w * v,
        center_xy + half_l * u + half_w * v,
        center_xy + half_l * u - half_w * v,
    ])


def projection_homography(camera_matrix, cell_from_camera, height_m):
    """Return the homography from the cell plane ``z=height_m`` to pixels.

    ``camera_matrix`` is the 3x3 pinhole matrix and ``cell_from_camera`` is
    the 4x4 ``T_cell_camera`` transform. The image is assumed undistorted.
    """
    matrix = _as_matrix(camera_matrix, (3, 3), 'camera_matrix')
    transform = _as_matrix(cell_from_camera, (4, 4), 'cell_from_camera')
    camera_from_cell = np.linalg.inv(transform)
    rotation = camera_from_cell[:3, :3]
    translation = camera_from_cell[:3, 3]
    return matrix @ np.column_stack([
        rotation[:, 0],
        rotation[:, 1],
        rotation[:, 2] * float(height_m) + translation,
    ])


def project_plane_points(points_xy, homography):
    """Project cell-plane ``(x, y)`` points to pixels with a homography."""
    points = np.asarray(points_xy, dtype=np.float64).reshape(-1, 2)
    homogeneous = np.column_stack([points, np.ones(len(points))])
    projected = homogeneous @ np.asarray(homography, dtype=np.float64).T
    depth = projected[:, 2]
    if np.any(np.abs(depth) < 1e-12):
        raise RectangleError('point projects behind the camera')
    return projected[:, :2] / depth[:, None]


def backproject_pixels(pixels, inverse_homography, height_m):
    """Map undistorted pixels on the cell plane to cell ``(x, y, height)``."""
    points = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    homogeneous = np.column_stack([points, np.ones(len(points))])
    mapped = homogeneous @ np.asarray(inverse_homography, dtype=np.float64).T
    depth = mapped[:, 2]
    if np.any(np.abs(depth) < 1e-12):
        raise RectangleError('pixel cannot be mapped to the cell plane')
    xy = mapped[:, :2] / depth[:, None]
    return np.column_stack([xy, np.full(len(xy), float(height_m))])


def _bilinear(image, x, y):
    """Return bilinear samples at float coordinates, or NaN outside the image."""
    height, width = image.shape[:2]
    if not (0.0 <= x < width - 1.0 and 0.0 <= y < height - 1.0):
        return float('nan')
    x0 = int(math.floor(x))
    y0 = int(math.floor(y))
    fx = x - x0
    fy = y - y0
    return float(
        image[y0, x0] * (1.0 - fx) * (1.0 - fy)
        + image[y0, x0 + 1] * fx * (1.0 - fy)
        + image[y0 + 1, x0] * (1.0 - fx) * fy
        + image[y0 + 1, x0 + 1] * fx * fy
    )


def _bilinear_grid(image, x, y):
    """Vectorised :func:`_bilinear` over coordinate arrays.

    Out-of-image samples are NaN, exactly like the scalar helper. The interior
    arithmetic is the same four-pixel blend, so a fit sees the same numbers;
    this only removes the per-pixel Python loop.
    """
    height, width = image.shape[:2]
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    valid = ((x >= 0.0) & (x < width - 1.0)
             & (y >= 0.0) & (y < height - 1.0))
    x0 = np.zeros(x.shape, dtype=np.int64)
    y0 = np.zeros(y.shape, dtype=np.int64)
    x0[valid] = np.floor(x[valid]).astype(np.int64)
    y0[valid] = np.floor(y[valid]).astype(np.int64)
    fx = np.where(valid, x - x0, 0.0)
    fy = np.where(valid, y - y0, 0.0)
    blended = (
        image[y0, x0] * (1.0 - fx) * (1.0 - fy)
        + image[y0, x0 + 1] * fx * (1.0 - fy)
        + image[y0 + 1, x0] * (1.0 - fx) * fy
        + image[y0 + 1, x0 + 1] * fx * fy
    )
    return np.where(valid, blended, np.nan)


def _sample_edge(image, start_px, end_px, inward_normal, search_px, samples):
    """Sample gradient peaks along one edge.

    Returns ``(pixels, gradients)`` for the valid peaks. The peak is the
    strongest absolute intensity derivative along the inward normal at each
    sample. Peaks at the search-band boundary are discarded because the true
    edge may lie outside the band.
    """
    start = np.asarray(start_px, dtype=np.float64)
    end = np.asarray(end_px, dtype=np.float64)
    direction = end - start
    length = float(np.linalg.norm(direction))
    if length <= 0.0:
        raise RectangleError('edge has zero length in the image')
    direction /= length
    normal = np.asarray(inward_normal, dtype=np.float64)
    normal_length = float(np.linalg.norm(normal))
    if normal_length <= 0.0:
        raise RectangleError('edge normal has zero length')
    normal /= normal_length

    offsets = np.arange(-int(search_px), int(search_px) + 1, dtype=np.float64)
    fractions = np.linspace(0.08, 0.92, int(samples))
    bases = start[None, :] + direction[None, :] * (
        fractions[:, None] * length)
    coordinates = bases[:, None, :] + offsets[None, :, None] * normal
    values = _bilinear_grid(
        image, coordinates[:, :, 0], coordinates[:, :, 1])
    finite = np.any(np.isfinite(values), axis=1)
    gradient = np.gradient(values, axis=1)
    gradient[~np.isfinite(gradient)] = 0.0
    index = np.argmax(np.abs(gradient), axis=1)
    rows = np.arange(len(fractions))
    keep = finite & (index != 0) & (index != len(offsets) - 1)
    if not np.any(keep):
        raise RectangleError('no gradient peaks found on an edge')
    return (coordinates[rows[keep], index[keep]],
            gradient[rows[keep], index[keep]])


def _fit_line(points_xy, reference_direction):
    """Robustly fit a line in the cell plane and orient it to a reference."""
    points = np.asarray(points_xy, dtype=np.float64).reshape(-1, 2)
    if len(points) < 3:
        raise RectangleError('an edge needs at least 3 samples')
    keep = np.ones(len(points), dtype=bool)
    for _ in range(5):
        current = points[keep]
        if len(current) < 3:
            raise RectangleError('an edge lost too many outliers')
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
    if np.dot(direction, reference_direction) < 0.0:
        direction = -direction
    direction /= np.linalg.norm(direction)
    normal = np.array([-direction[1], direction[0]])
    residual = (current - mean) @ normal
    return mean, direction, keep, residual


def _intersect(first_point, first_direction, second_point, second_direction):
    """Return the intersection of two 2-D lines."""
    matrix = np.column_stack([first_direction, -second_direction])
    determinant = float(np.linalg.det(matrix))
    if abs(determinant) < 1e-9:
        raise RectangleError('the two edges are parallel')
    parameters = np.linalg.solve(matrix, second_point - first_point)
    return first_point + parameters[0] * first_direction


def detect_known_rectangle(
    image,
    camera_matrix,
    cell_from_camera,
    expected_center_m,
    expected_yaw_rad,
    length_m,
    width_m,
    height_m,
    *,
    search_px=16,
    samples=64,
    max_shift_m=0.02,
    max_yaw_shift_deg=6.0,
    max_edge_rms_m=0.003,
    max_edge_max_m=0.012,
    min_inlier_fraction=0.5,
    min_gradient=2.0,
    max_orthogonality_deg=5.0,
):
    """Measure a known rectangle around an operator-supplied seed pose.

    ``image`` must be an undistorted 2-D grayscale array. The seed is the
    approximate top-face centre in the cell frame and its long-axis yaw.
    Raises :class:`RectangleError` when the edges are not found, the fits are
    not straight enough, or the result moves further than the seed bounds.
    """
    grayscale = np.asarray(image, dtype=np.float64)
    if grayscale.ndim != 2:
        raise RectangleError('image must be a 2-D grayscale array')
    if not np.all(np.isfinite(grayscale)):
        raise RectangleError('image must contain only finite values')
    matrix = _as_matrix(camera_matrix, (3, 3), 'camera_matrix')
    transform = _as_matrix(cell_from_camera, (4, 4), 'cell_from_camera')
    center = _as_point(expected_center_m, 'expected_center_m')
    expected_yaw = float(expected_yaw_rad)
    if not math.isfinite(expected_yaw):
        raise RectangleError('expected_yaw_rad must be finite')
    if length_m <= 0.0 or width_m <= 0.0:
        raise RectangleError('rectangle dimensions must be positive')
    if height_m < 0.0:
        raise RectangleError('height_m must be non-negative')
    if search_px < 1 or samples < 8:
        raise RectangleError('search_px and samples are too small')

    homography = projection_homography(matrix, transform, height_m)
    inverse = np.linalg.inv(homography)
    yaw = _wrap_half_pi(expected_yaw)
    rotation = rectangle_rotation(yaw)
    u = rotation[:2, 0]
    v = rotation[:2, 1]
    half_l = length_m / 2.0
    half_w = width_m / 2.0
    center_xy = center[:2]

    bl = center_xy - half_l * u - half_w * v
    br = center_xy - half_l * u + half_w * v
    fr = center_xy + half_l * u + half_w * v
    corners_px = project_plane_points(np.array([bl, br, fr]), homography)
    bl_px, br_px, fr_px = corners_px
    center_px = project_plane_points(center_xy.reshape(1, 2), homography)[0]

    far_mid = (bl_px + br_px) / 2.0
    right_mid = (br_px + fr_px) / 2.0
    far_normal = center_px - far_mid
    right_normal = center_px - right_mid
    if np.linalg.norm(far_normal) < 1.0 or np.linalg.norm(right_normal) < 1.0:
        raise RectangleError('seed rectangle is too small in the image')

    far_pixels, far_gradients = _sample_edge(
        grayscale, bl_px, br_px, far_normal, search_px, samples)
    right_pixels, right_gradients = _sample_edge(
        grayscale, br_px, fr_px, right_normal, search_px, samples)

    far_cell = backproject_pixels(far_pixels, inverse, height_m)[:, :2]
    right_cell = backproject_pixels(right_pixels, inverse, height_m)[:, :2]
    far_point, far_direction, far_keep, far_residual = _fit_line(far_cell, v)
    right_point, right_direction, right_keep, right_residual = _fit_line(
        right_cell, u)

    def edge_fit(point, direction, keep, residual, pixels, gradients):
        kept_pixels = pixels[keep]
        kept_cell = backproject_pixels(kept_pixels, inverse, height_m)[:, :2]
        # Project each sample onto the fitted line before returning it to the
        # image. Projecting the raw sample would report ~0 px because the
        # sample itself defines the back-projected point.
        offset = kept_cell - point
        on_line = point + np.outer(offset @ direction, direction)
        projected = project_plane_points(on_line, homography)
        reprojection = np.linalg.norm(projected - kept_pixels, axis=1)
        return EdgeFit(
            point_m=point,
            direction=direction,
            inliers=int(keep.sum()),
            rms_m=float(np.sqrt(np.mean(residual ** 2))),
            max_m=float(np.max(np.abs(residual))),
            gradient=float(np.median(np.abs(gradients))),
            reprojection_rms_px=float(np.sqrt(np.mean(reprojection ** 2))),
        )

    far_fit = edge_fit(
        far_point, far_direction, far_keep, far_residual,
        far_pixels, far_gradients)
    right_fit = edge_fit(
        right_point, right_direction, right_keep, right_residual,
        right_pixels, right_gradients)

    for name, fit, total in (
            ('far', far_fit, len(far_pixels)),
            ('right', right_fit, len(right_pixels))):
        if fit.inliers < 3 or fit.inliers / float(total) < min_inlier_fraction:
            raise RectangleError(
                '{} edge has too few inliers ({}/{})'.format(
                    name, fit.inliers, total))
        if fit.rms_m > max_edge_rms_m or fit.max_m > max_edge_max_m:
            raise RectangleError(
                '{} edge is not straight (rms {:.2f} mm, max {:.2f} mm)'.format(
                    name, fit.rms_m * 1e3, fit.max_m * 1e3))
        if fit.gradient < min_gradient:
            raise RectangleError(
                '{} edge contrast is too low ({:.2f})'.format(
                    name, fit.gradient))

    right_yaw = math.atan2(right_fit.direction[1], right_fit.direction[0])
    far_yaw = _wrap_half_pi(
        math.atan2(far_fit.direction[1], far_fit.direction[0]) - math.pi / 2.0)
    orthogonality = _wrap_half_pi(far_yaw - right_yaw)
    if abs(math.degrees(orthogonality)) > max_orthogonality_deg:
        raise RectangleError(
            'the two edges are not perpendicular ({:.1f} deg)'.format(
                math.degrees(orthogonality)))
    # The long (+x) edge is the stronger, longer fit and is the yaw reference.
    # The far edge still constrains the corner and must be perpendicular.
    measured_yaw = _wrap_half_pi(right_yaw)
    measured_u = np.array([math.cos(measured_yaw), math.sin(measured_yaw)])
    measured_v = np.array([-math.sin(measured_yaw), math.cos(measured_yaw)])

    corner = _intersect(
        far_fit.point_m, far_fit.direction,
        right_fit.point_m, right_fit.direction)
    measured_center = corner + half_l * measured_u - half_w * measured_v
    shift = float(np.linalg.norm(measured_center - center_xy))
    yaw_shift = _wrap_half_pi(measured_yaw - yaw)
    if shift > max_shift_m:
        raise RectangleError(
            'measured centre moved {:.1f} mm from the seed (limit {:.1f} mm)'
            .format(shift * 1e3, max_shift_m * 1e3))
    if abs(math.degrees(yaw_shift)) > max_yaw_shift_deg:
        raise RectangleError(
            'measured yaw moved {:.1f} deg from the seed (limit {:.1f} deg)'
            .format(math.degrees(yaw_shift), max_yaw_shift_deg))

    reprojection = float(np.sqrt(np.mean([
        far_fit.reprojection_rms_px ** 2,
        right_fit.reprojection_rms_px ** 2,
    ])))
    measured_transform = np.eye(4)
    measured_transform[:3, :3] = rectangle_rotation(measured_yaw)
    measured_transform[:3, 3] = [
        float(measured_center[0]), float(measured_center[1]), float(height_m)]
    return RectangleTarget(
        center_m=measured_transform[:3, 3].copy(),
        yaw_rad=measured_yaw,
        transform=measured_transform,
        length_m=float(length_m),
        width_m=float(width_m),
        height_m=float(height_m),
        corner_m=np.array([
            float(corner[0]), float(corner[1]), float(height_m)]),
        edges=(far_fit, right_fit),
        samples=int(far_fit.inliers + right_fit.inliers),
        reprojection_rms_px=reprojection,
        seed_shift_m=shift,
        seed_yaw_shift_rad=yaw_shift,
    )


def scan_seeds(
    image,
    camera_matrix,
    cell_from_camera,
    seed_center_m,
    seed_yaw_rad,
    length_m,
    width_m,
    height_m,
    *,
    radius_m=0.0,
    step_m=0.003,
    yaw_offsets_deg=(0.0,),
    max_rms_m=0.0025,
    **detect_kwargs,
):
    """Scan a grid of seeds around a rough pose and keep the best edge fit.

    The translucent grid tray defeats a single seed: the fit only converges
    within ~2-3 mm, and the YOLO mask centre is biased by 10-15 mm. This is the
    whole scan in one place so the operator CLIs share it.

    Returns ``(result, rms_m)`` for the fit with the smallest worst-edge RMS,
    or ``None`` when no seed produces a fit inside ``max_rms_m``.
    """
    radius = max(0.0, float(radius_m))
    step = max(1e-6, float(step_m))
    offsets = np.arange(-radius, radius + 1e-9, step) if radius > 0.0 else \
        np.array([0.0])
    yaws = [float(value) for value in yaw_offsets_deg]
    best = None
    best_metric = float('inf')
    for dx in offsets:
        for dy in offsets:
            for extra_yaw in yaws:
                try:
                    result = detect_known_rectangle(
                        image, camera_matrix, cell_from_camera,
                        (float(seed_center_m[0]) + dx, float(seed_center_m[1]) + dy),
                        float(seed_yaw_rad) + math.radians(extra_yaw),
                        length_m, width_m, height_m, **detect_kwargs)
                except RectangleError:
                    continue
                metric = max(edge.max_m for edge in result.edges)
                if metric < best_metric:
                    best_metric = metric
                    best = result
    if best is None:
        return None
    rms_m = max(edge.rms_m for edge in best.edges)
    if rms_m > float(max_rms_m):
        return None
    return best, float(rms_m)
