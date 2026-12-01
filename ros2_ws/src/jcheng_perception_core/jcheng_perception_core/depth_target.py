"""Depth target measurement in the fixed-cell frame (ROS-free core).

The input is one depth image that is already registered to the calibrated
colour camera (Orbbec ``ALIGN_D2C_SW`` or an equivalent rectification), the
camera intrinsics and distortion, and the registered ``cell -> camera``
transform. The output is the top-face rectangle of an object standing on the
table: cell-frame centre, yaw, length/width, height above the table and a
``cell -> target`` transform.

Geometry. A depth pixel ``(u, v)`` is undistorted to a normalised ray
``(x_n, y_n, 1)``; the depth value is the z-depth along that ray, so the
camera-frame point is ``(x_n * z, y_n * z, z)``. The cell frame is the
measured fixed-cell frame (+x forward, +y left, +z up, table ``z = 0``).

Segmentation. Points are transformed to the cell frame and split by height:
points within the table band belong to the table (they feed the plane check),
points between ``z_min`` and ``z_max`` are object candidates. Candidates are
connected into clusters; a cluster is a target only if its low percentile
touches the table (an object at rest), not if it hangs from above (a gripper).
The top band of the chosen cluster (within ``top_band`` of its 95th height
percentile) is fitted with a minimum-area rectangle; its centre, size, yaw and
median height form the result.

Translucent objects are a documented limit: the depth sees their rim and walls
but often not the top surface, so the rectangle is fitted to the rim outline.
The ``fill`` and ``boundary_rms_m`` fields report how hollow that outline is.

No OpenCV is imported: undistortion, connected components and the rotating
calipers are numpy-only so the module runs on the Pi edge and in tests.
"""

from __future__ import annotations

import dataclasses
import functools
import math

import numpy as np


class DepthTargetError(ValueError):
    """Raised when no usable target can be measured from the depth image."""


@dataclasses.dataclass(frozen=True)
class DepthCamera:
    """Pinhole camera with OpenCV radial-tangential distortion."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    k1: float = 0.0
    k2: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    k3: float = 0.0

    @classmethod
    def from_mapping(cls, intrinsic, distortion=None, *, width=None, height=None):
        """Build from the capture-meta ``intrinsic``/``distortion`` mappings."""
        distortion = distortion or {}
        return cls(
            fx=float(intrinsic['fx']),
            fy=float(intrinsic['fy']),
            cx=float(intrinsic['cx']),
            cy=float(intrinsic['cy']),
            width=int(width if width is not None else intrinsic['width']),
            height=int(height if height is not None else intrinsic['height']),
            k1=float(distortion.get('k1', 0.0)),
            k2=float(distortion.get('k2', 0.0)),
            p1=float(distortion.get('p1', 0.0)),
            p2=float(distortion.get('p2', 0.0)),
            k3=float(distortion.get('k3', 0.0)),
        )

    @property
    def matrix(self):
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64)

    @property
    def distortion(self):
        return np.array(
            [self.k1, self.k2, self.p1, self.p2, self.k3], dtype=np.float64)

    def rays(self):
        """Undistorted normalised rays ``(x_n, y_n)`` for every pixel."""
        return _rays_for(self)


@functools.lru_cache(maxsize=8)
def _rays_for(camera: DepthCamera):
    u = np.arange(camera.width, dtype=np.float64)
    v = np.arange(camera.height, dtype=np.float64)
    uu, vv = np.meshgrid(u, v)
    xd = (uu - camera.cx) / camera.fx
    yd = (vv - camera.cy) / camera.fy
    if camera.k1 == camera.k2 == camera.k3 == camera.p1 == camera.p2 == 0.0:
        return np.stack([xd, yd], axis=-1)
    x = xd.copy()
    y = yd.copy()
    for _ in range(8):
        r2 = x * x + y * y
        radial = 1.0 + camera.k1 * r2 + camera.k2 * r2 * r2 \
            + camera.k3 * r2 * r2 * r2
        dx = 2.0 * camera.p1 * x * y + camera.p2 * (r2 + 2.0 * x * x)
        dy = camera.p1 * (r2 + 2.0 * y * y) + 2.0 * camera.p2 * x * y
        x = (xd - dx) / radial
        y = (yd - dy) / radial
    return np.stack([x, y], axis=-1)


@dataclasses.dataclass(frozen=True)
class TableFit:
    """The table plane as seen by the depth camera, in cell coordinates."""

    offset_m: float
    slope_x: float
    slope_y: float
    tilt_deg: float
    rms_m: float
    inliers: int
    points: int

    @property
    def offset_mm(self):
        return self.offset_m * 1e3

    @property
    def slope_x_mm_per_m(self):
        return self.slope_x * 1e3

    @property
    def slope_y_mm_per_m(self):
        return self.slope_y * 1e3


@dataclasses.dataclass(frozen=True)
class TopPlane:
    """A robust plane fit to the top band, in cell coordinates."""

    offset_m: float
    slope_x: float
    slope_y: float
    tilt_deg: float
    rms_m: float
    inliers: int
    points: int

    @property
    def offset_mm(self):
        return self.offset_m * 1e3

    @property
    def rms_mm(self):
        return self.rms_m * 1e3


@dataclasses.dataclass(frozen=True)
class LineFit:
    """A RANSAC/TLS line in the cell XY plane."""

    direction: np.ndarray
    inliers: int
    span_m: float
    rms_m: float


@dataclasses.dataclass(frozen=True)
class DepthTarget:
    """A measured top-face rectangle in the cell frame.

    ``yaw_source`` records how the long-axis yaw was obtained: ``side_wall``
    (RANSAC line on the visible vertical wall), ``top_edge`` (total least
    squares on the top-band outline) or ``seed`` (the min-area rectangle
    alone). ``wall_span_m``/``wall_rms_m`` describe the wall-line fit and
    ``edge_sides`` the number of top-band sides that contributed.
    """

    center_m: np.ndarray
    yaw_rad: float
    length_m: float
    width_m: float
    height_m: float
    transform: np.ndarray
    points: int
    top_points: int
    fill: float
    boundary_rms_m: float
    top_spread_m: float = 0.0
    resolution: tuple = (0, 0)
    table: TableFit | None = None
    top_plane: TopPlane | None = None
    yaw_source: str = 'seed'
    wall_span_m: float = 0.0
    wall_rms_m: float = 0.0
    edge_sides: int = 0

    @property
    def yaw_deg(self):
        return math.degrees(self.yaw_rad)


def backproject(depth_m, camera, *, min_depth_m=0.10, max_depth_m=5.0):
    """Return ``(points_cam, uv, valid)`` for a metric depth image.

    ``points_cam`` is ``(N, 3)`` in the camera optical frame, ``uv`` is the
    matching ``(N, 2)`` integer pixel list and ``valid`` is the boolean image
    mask within ``[min_depth_m, max_depth_m]``.
    """
    depth = np.asarray(depth_m, dtype=np.float64)
    if depth.shape != (camera.height, camera.width):
        raise DepthTargetError(
            'depth shape {} does not match camera {}x{}'.format(
                depth.shape, camera.width, camera.height))
    valid = np.isfinite(depth) & (depth >= min_depth_m) \
        & (depth <= max_depth_m)
    if not valid.any():
        raise DepthTargetError('no valid depth pixels')
    rays = camera.rays()
    xy = rays[valid]
    z = depth[valid]
    points = np.column_stack([xy[:, 0] * z, xy[:, 1] * z, z])
    vv, uu = np.nonzero(valid)
    uv = np.column_stack([uu, vv]).astype(np.int32)
    return points, uv, valid


def to_cell(points_cam, cell_from_camera):
    """Apply a 4x4 transform to an ``(N, 3)`` point array."""
    matrix = np.asarray(cell_from_camera, dtype=np.float64)
    if matrix.shape != (4, 4):
        raise DepthTargetError('cell_from_camera must be 4x4')
    return points_cam @ matrix[:3, :3].T + matrix[:3, 3]


def _fit_plane_z(points, inlier_m, iterations=6, min_points=50):
    """Fit ``z = a x + b y + c`` robustly and return ``(a, b, c, rms, n)``."""
    sel = np.abs(points[:, 2]) <= 2.0 * inlier_m + 0.02
    if sel.sum() < min_points:
        sel = np.ones(len(points), dtype=bool)
    coefficients = np.zeros(3)
    for _ in range(iterations):
        x = points[sel, 0]
        y = points[sel, 1]
        z = points[sel, 2]
        design = np.column_stack([x, y, np.ones_like(x)])
        coefficients, *_ = np.linalg.lstsq(design, z, rcond=None)
        residual = points[:, 2] - (
            coefficients[0] * points[:, 0]
            + coefficients[1] * points[:, 1]
            + coefficients[2])
        next_sel = np.abs(residual) <= inlier_m
        if next_sel.sum() < min_points:
            break
        if np.array_equal(next_sel, sel):
            sel = next_sel
            break
        sel = next_sel
    residual = points[sel, 2] - (
        coefficients[0] * points[sel, 0]
        + coefficients[1] * points[sel, 1]
        + coefficients[2])
    rms = float(np.sqrt(np.mean(residual * residual))) if residual.size else 0.0
    a, b, c = (float(value) for value in coefficients)
    return a, b, c, rms, int(sel.sum())


def fit_table(points_cell, *, inlier_m=0.006, table_band_m=0.12):
    """Fit the ``z = 0`` table plane in cell coordinates."""
    if len(points_cell) < 200:
        raise DepthTargetError('too few points for a table fit')
    near = np.abs(points_cell[:, 2]) <= table_band_m
    if near.sum() < 200:
        raise DepthTargetError('no points near the table plane')
    a, b, c, rms, inliers = _fit_plane_z(points_cell[near], inlier_m)
    tilt = math.degrees(math.acos(1.0 / math.sqrt(1.0 + a * a + b * b)))
    offset = c / math.sqrt(1.0 + a * a + b * b)
    return TableFit(
        offset_m=c,
        slope_x=a,
        slope_y=b,
        tilt_deg=tilt,
        rms_m=rms,
        inliers=inliers,
        points=int(near.sum()))


def estimate_depth_scale(
        depth_m, camera, cell_from_camera, *,
        x_range=(0.05, 0.55), y_range=(-0.30, 0.30),
        gate=0.35, inlier_m=0.006):
    """Estimate the metric depth scale from the known table plane.

    Every pixel of the registered ``cell -> camera`` transform predicts the
    z-depth at which its ray meets the table ``z = 0``. Table pixels pass that
    gate within ``gate`` of the prediction, so the median measured/predicted
    ratio is the depth stream's scale relative to the cell frame. Scaling the
    depth by ``1 / ratio`` makes the stream consistent with the same cell
    frame the arm uses.

    This is a source calibration, not a claim about the sensor's factory unit.
    """
    depth = np.asarray(depth_m, dtype=np.float64)
    if depth.shape != (camera.height, camera.width):
        raise DepthTargetError('depth shape does not match the camera')
    rays = camera.rays()
    directions = np.stack(
        [rays[..., 0], rays[..., 1], np.ones_like(rays[..., 0])], axis=-1)
    matrix = np.asarray(cell_from_camera, dtype=np.float64)
    normal = matrix[2, :3]
    offset = float(matrix[2, 3])
    denominator = directions @ normal
    with np.errstate(divide='ignore', invalid='ignore'):
        predicted = -offset / denominator
    predicted = np.where(np.isfinite(predicted), predicted, 0.0)
    points_cell = to_cell(
        (directions * predicted[..., None]).reshape(-1, 3), matrix)
    points_cell = points_cell.reshape(camera.height, camera.width, 3)
    region = ((points_cell[..., 0] >= x_range[0])
              & (points_cell[..., 0] <= x_range[1])
              & (points_cell[..., 1] >= y_range[0])
              & (points_cell[..., 1] <= y_range[1]))
    valid = (depth > 0.10) & (depth < 3.0) & (predicted > 0.20) \
        & (predicted < 1.50) & region
    if valid.sum() < 2000:
        raise DepthTargetError('too few table pixels for a scale estimate')
    ratio = depth / predicted
    selected = valid & (np.abs(ratio - 1.0) <= gate)
    if selected.sum() < 2000:
        raise DepthTargetError('no table pixels passed the scale gate')
    scale = 1.0 / float(np.median(ratio[selected]))
    # One tightening pass around the fitted scale.
    for _ in range(2):
        selected = valid & (np.abs(depth * scale - predicted) <= 0.020)
        if selected.sum() < 2000:
            break
        scale = 1.0 / float(np.median(
            (depth[selected] / predicted[selected])))
    residual = depth[selected] * scale - predicted[selected]
    rows = np.nonzero(selected.ravel())[0]
    table_points = to_cell(
        (directions.reshape(-1, 3)[rows]
         * (depth.ravel()[rows] * scale)[:, None]), matrix)
    fit = fit_table(table_points, inlier_m=inlier_m, table_band_m=0.03)
    fit = dataclasses.replace(
        fit,
        rms_m=float(np.sqrt(np.mean(residual * residual))),
        points=int(selected.sum()))
    return scale, fit


def _convex_hull(points_xy):
    """Monotone-chain convex hull; returns hull points counter-clockwise."""
    points = np.unique(np.round(np.asarray(points_xy, dtype=np.float64), 9),
                       axis=0)
    if len(points) < 3:
        return points

    def cross(origin, a, b):
        return ((a[0] - origin[0]) * (b[1] - origin[1])
                - (a[1] - origin[1]) * (b[0] - origin[0]))

    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(tuple(point))
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(tuple(point))
    return np.array(lower[:-1] + upper[:-1])


def _normalise_yaw(yaw):
    """Normalise a rectangle yaw to ``[-pi/2, pi/2)``."""
    return (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0


@dataclasses.dataclass(frozen=True)
class Rectangle2D:
    center: np.ndarray
    length: float
    width: float
    yaw_rad: float
    hull_points: int


def oriented_rectangle(points_xy):
    """Minimum-area rectangle of a 2D point set (rotating calipers)."""
    points = np.asarray(points_xy, dtype=np.float64)
    if len(points) < 4:
        raise DepthTargetError('too few points for a rectangle fit')
    hull = _convex_hull(points)
    if len(hull) < 3:
        raise DepthTargetError('degenerate convex hull')
    best = None
    for index in range(len(hull)):
        start = hull[index]
        end = hull[(index + 1) % len(hull)]
        edge = end - start
        norm = math.hypot(edge[0], edge[1])
        if norm < 1e-9:
            continue
        direction = edge / norm
        normal = np.array([-direction[1], direction[0]])
        along = hull @ direction
        across = hull @ normal
        length = float(along.max() - along.min())
        width = float(across.max() - across.min())
        area = length * width
        if best is None or area < best[0]:
            center = (direction * (along.max() + along.min()) / 2.0
                      + normal * (across.max() + across.min()) / 2.0)
            best = (area, center, length, width, direction)
    _, center, length, width, direction = best
    if width > length:
        length, width = width, length
        direction = np.array([-direction[1], direction[0]])
    yaw = _normalise_yaw(math.atan2(direction[1], direction[0]))
    return Rectangle2D(
        center=np.asarray(center, dtype=np.float64),
        length=length,
        width=width,
        yaw_rad=yaw,
        hull_points=int(len(hull)))


def _fold_to_reference(yaw_rad, reference_rad):
    """Fold a line/rectangle direction to the representative nearest ``reference``.

    Directions are modulo pi; the result is in ``[-pi/2, pi/2)`` relative to
    the reference.
    """
    return (yaw_rad - reference_rad + math.pi / 2.0) % math.pi - math.pi / 2.0


def _tls_line(points_xy):
    """Total-least-squares line with one MAD outlier pass.

    Returns a ``LineFit`` with the direction, inlier count, inlier span and
    residual RMS, or ``None`` when the points are degenerate.
    """
    points = np.asarray(points_xy, dtype=np.float64)
    if len(points) < 8:
        return None
    mean = points.mean(axis=0)
    centred = points - mean
    _, _, vectors = np.linalg.svd(centred, full_matrices=False)
    direction = vectors[0]
    normal = np.array([-direction[1], direction[0]])
    residual = np.abs(centred @ normal)
    spread = np.median(np.abs(residual - np.median(residual))) * 1.4826
    gate = max(3.0 * spread, 0.002)
    keep = residual <= gate
    if 8 <= keep.sum() < len(points):
        points = points[keep]
        centred = points - points.mean(axis=0)
        _, _, vectors = np.linalg.svd(centred, full_matrices=False)
        direction = vectors[0]
        normal = np.array([-direction[1], direction[0]])
    along = centred @ direction
    residual = centred @ normal
    return LineFit(
        direction=direction,
        inliers=int(len(points)),
        span_m=float(along.max() - along.min()),
        rms_m=float(np.sqrt(np.mean(residual * residual))))


def _ransac_line(points_xy, *, threshold_m=0.003, iterations=200, seed=0):
    """RANSAC line on a 2D point set; returns ``LineFit`` or ``None``.

    The line with the most inliers wins, so a long visible object edge beats
    short fragments in the same band. The sampled pairs use a fixed seed so
    repeated measurements of one frame are deterministic.
    """
    points = np.asarray(points_xy, dtype=np.float64)
    if len(points) < 16:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iterations):
        first, second = rng.choice(len(points), 2, replace=False)
        delta = points[second] - points[first]
        norm = math.hypot(delta[0], delta[1])
        if norm < 1e-9:
            continue
        direction = delta / norm
        normal = np.array([-direction[1], direction[0]])
        residual = np.abs((points - points[first]) @ normal)
        count = int((residual <= threshold_m).sum())
        if best is None or count > best[0]:
            best = (count, residual)
    if best is None or best[0] < 16:
        return None
    inliers = points[best[1] <= threshold_m]
    # The RANSAC inlier set can still contain a corner or an adjacent wall;
    # one MAD pass on the inliers removes that minority before the final fit.
    return _tls_line(inliers)


def _ransac_plane_z(points_xyz, *, threshold_m=0.003, iterations=120, seed=0):
    """RANSAC fit of ``z = a x + b y + c`` to the top band."""
    points = np.asarray(points_xyz, dtype=np.float64)
    if len(points) < 50:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iterations):
        sample = points[rng.choice(len(points), 3, replace=False)]
        design = np.column_stack(
            [sample[:, 0], sample[:, 1], np.ones(3)])
        try:
            coefficients = np.linalg.solve(design, sample[:, 2])
        except np.linalg.LinAlgError:
            continue
        residual = np.abs(
            points[:, 2] - (coefficients[0] * points[:, 0]
                            + coefficients[1] * points[:, 1]
                            + coefficients[2]))
        count = int((residual <= threshold_m).sum())
        if best is None or count > best[0]:
            best = (count, residual)
    if best is None or best[0] < 50:
        return None
    inliers = points[best[1] <= threshold_m]
    design = np.column_stack(
        [inliers[:, 0], inliers[:, 1], np.ones(len(inliers))])
    coefficients, *_ = np.linalg.lstsq(design, inliers[:, 2], rcond=None)
    coefficient_x, coefficient_y, offset = (
        float(value) for value in coefficients)
    residual = inliers[:, 2] - (
        coefficient_x * inliers[:, 0] + coefficient_y * inliers[:, 1]
        + offset)
    rms = float(np.sqrt(np.mean(residual * residual)))
    tilt = math.degrees(math.acos(
        1.0 / math.sqrt(1.0 + coefficient_x ** 2 + coefficient_y ** 2)))
    return TopPlane(
        offset_m=offset,
        slope_x=coefficient_x,
        slope_y=coefficient_y,
        tilt_deg=tilt,
        rms_m=rms,
        inliers=int(len(inliers)),
        points=int(len(points)))


@dataclasses.dataclass(frozen=True)
class RefinedPose:
    """The refined top-face rectangle plus its yaw evidence."""

    center_m: np.ndarray
    yaw_rad: float
    length_m: float
    width_m: float
    yaw_source: str
    wall_span_m: float
    wall_rms_m: float
    edge_sides: int
    top_plane: TopPlane | None


def _trimmed_rectangle(points_xy, yaw_rad, trim):
    """Centre/extents along ``yaw_rad`` from symmetric quantiles."""
    direction = np.array([math.cos(yaw_rad), math.sin(yaw_rad)])
    normal = np.array([-direction[1], direction[0]])
    along = points_xy @ direction
    across = points_xy @ normal
    low, high = 100.0 * trim, 100.0 * (1.0 - trim)
    along_min, along_max = np.percentile(along, [low, high])
    across_min, across_max = np.percentile(across, [low, high])
    center = (direction * (along_min + along_max) / 2.0
              + normal * (across_min + across_max) / 2.0)
    return (center, float(along_max - along_min),
            float(across_max - across_min))


def refine_target_pose(
        top_xy, top_xyz, cluster_xyz, seed, *, height_m, z_min_m,
        top_band_m, edge_band_m=0.010, trim=0.002):
    """Refine the seed rectangle's yaw and re-measure its centre.

    The translucent-top problem is geometric: the top surface returns are
    noisy and rounded, so the min-area rectangle's yaw swings by degrees.
    A vertical side wall, where visible, is a long straight edge in the cell
    XY projection and is measured by RANSAC (``side_wall``). Otherwise the
    top-band outline is fitted with one TLS line per side (``top_edge``).
    The rectangle centre and extents then come from symmetric ``trim``
    quantiles (0.2 % by default) along the refined axes, which removes the extreme-point jitter. The
    seed min-area rectangle remains the fallback (``seed``).
    """
    seed_yaw = float(seed.yaw_rad)
    yaw = seed_yaw
    source = 'seed'
    wall_span = 0.0
    wall_rms = 0.0
    edge_sides = 0

    # Side wall: the band below the top, where a vertical wall projects to a
    # long straight line. A flat object has no such band and keeps the seed.
    wall_min = max(float(z_min_m), 0.12 * float(height_m))
    wall_max = min(0.55 * float(height_m),
                   float(height_m) - 0.006)
    if wall_max - wall_min >= 0.004:
        band = cluster_xyz[
            (cluster_xyz[:, 2] >= wall_min)
            & (cluster_xyz[:, 2] <= wall_max)]
        line = _ransac_line(band[:, :2], threshold_m=0.003)
        if line is not None:
            folded = _fold_to_reference(
                math.atan2(line.direction[1], line.direction[0]), seed_yaw)
            enough = (
                line.inliers >= max(80, int(0.30 * len(band)))
                and line.span_m >= max(0.5 * seed.length, 0.05)
                and line.rms_m <= 0.004
                and abs(folded) <= math.radians(15.0))
            if enough:
                yaw = seed_yaw + folded
                source = 'side_wall'
                wall_span = line.span_m
                wall_rms = line.rms_m

    # Top-band outline: a raised top (thicker than the top band) is fitted
    # with one robust TLS line per side. Long sides dominate when the
    # footprint is clearly elongated; short sides carry fewer points.
    if source == 'seed' and height_m > top_band_m + 0.004:
        centre = seed.center
        direction = np.array(
            [math.cos(seed_yaw), math.sin(seed_yaw)])
        normal = np.array([-direction[1], direction[0]])
        relative = top_xy - centre
        along = relative @ direction
        across = relative @ normal
        half_length = seed.length / 2.0
        half_width = seed.width / 2.0
        sides = {
            '-v': (np.abs(across + half_width),
                   np.abs(along) <= half_length + edge_band_m),
            '+v': (np.abs(across - half_width),
                   np.abs(along) <= half_length + edge_band_m),
        }
        if seed.length < 1.2 * seed.width:
            sides['-u'] = (np.abs(along + half_length),
                           np.abs(across) <= half_width + edge_band_m)
            sides['+u'] = (np.abs(along - half_length),
                           np.abs(across) <= half_width + edge_band_m)
        angles = []
        weights = []
        for distance, extent in sides.values():
            selected = (distance <= edge_band_m) & extent
            if selected.sum() < 20:
                continue
            fitted = _tls_line(top_xy[selected])
            if fitted is None:
                continue
            edge_direction = fitted.direction
            inliers = fitted.inliers
            folded = _fold_to_reference(
                math.atan2(edge_direction[1], edge_direction[0]), seed_yaw)
            angles.append(4.0 * folded)
            weights.append(float(inliers))
        if len(angles) >= 2:
            weight = np.asarray(weights)
            folded = math.atan2(
                float(np.sum(weight * np.sin(angles))),
                float(np.sum(weight * np.cos(angles)))) / 4.0
            if abs(folded) <= math.radians(10.0):
                yaw = seed_yaw + folded
                source = 'top_edge'
                edge_sides = len(angles)

    yaw = _normalise_yaw(yaw)
    center_xy, length, width = _trimmed_rectangle(top_xy, yaw, trim)
    height = float(np.percentile(top_xyz[:, 2], 95))
    center = np.array([center_xy[0], center_xy[1], height])
    return RefinedPose(
        center_m=center,
        yaw_rad=yaw,
        length_m=length,
        width_m=width,
        yaw_source=source,
        wall_span_m=wall_span,
        wall_rms_m=wall_rms,
        edge_sides=edge_sides,
        top_plane=_ransac_plane_z(top_xyz))


def _dilate(mask, iterations):
    result = mask
    for _ in range(max(0, int(iterations))):
        padded = np.pad(result, 1, mode='constant')
        grown = np.zeros_like(result)
        for dy in (0, 1, 2):
            for dx in (0, 1, 2):
                grown |= padded[dy:dy + result.shape[0],
                                dx:dx + result.shape[1]]
        result = grown
    return result


def _label(mask):
    """8-connected component labels; returns ``(labels, count)``."""
    height, width = mask.shape
    labels = np.zeros((height, width), dtype=np.int32)
    count = 0
    rows, cols = np.nonzero(mask)
    for row, col in zip(rows.tolist(), cols.tolist()):
        if labels[row, col]:
            continue
        count += 1
        stack = [(row, col)]
        labels[row, col] = count
        while stack:
            y, x = stack.pop()
            for yy in (y - 1, y, y + 1):
                if yy < 0 or yy >= height:
                    continue
                for xx in (x - 1, x, x + 1):
                    if xx < 0 or xx >= width:
                        continue
                    if mask[yy, xx] and labels[yy, xx] == 0:
                        labels[yy, xx] = count
                        stack.append((yy, xx))
    return labels, count


def _density_filter(points_xy, cell_m=0.005, min_count=3):
    """Drop isolated points: keep 5 mm cells that contain at least 3 points."""
    if len(points_xy) == 0:
        return points_xy
    keys = np.floor(points_xy / cell_m).astype(np.int64)
    unique, inverse, counts = np.unique(
        keys, axis=0, return_inverse=True, return_counts=True)
    keep = counts[inverse] >= min_count
    return points_xy[keep]


def _boundary_distance(points_xy, rectangle):
    direction = np.array(
        [math.cos(rectangle.yaw_rad), math.sin(rectangle.yaw_rad)])
    normal = np.array([-direction[1], direction[0]])
    centred = points_xy - rectangle.center
    along = np.abs(centred @ direction)
    across = np.abs(centred @ normal)
    half_length = rectangle.length / 2.0
    half_width = rectangle.width / 2.0
    inside = (along <= half_length) & (across <= half_width)
    distance = np.empty(len(points_xy))
    distance[inside] = np.minimum(
        half_length - along[inside], half_width - across[inside])
    outside = ~inside
    if outside.any():
        distance[outside] = np.hypot(
            np.maximum(along[outside] - half_length, 0.0),
            np.maximum(across[outside] - half_width, 0.0))
    return distance


def _fill_fraction(points_xy, rectangle, cell_m=0.005):
    """Fraction of the rectangle's 5 mm cells that contain a point."""
    direction = np.array(
        [math.cos(rectangle.yaw_rad), math.sin(rectangle.yaw_rad)])
    normal = np.array([-direction[1], direction[0]])
    centred = points_xy - rectangle.center
    along = centred @ direction + rectangle.length / 2.0
    across = centred @ normal + rectangle.width / 2.0
    columns = max(1, int(math.ceil(rectangle.length / cell_m)))
    rows = max(1, int(math.ceil(rectangle.width / cell_m)))
    col = np.clip((along / cell_m).astype(np.int64), 0, columns - 1)
    row = np.clip((across / cell_m).astype(np.int64), 0, rows - 1)
    occupied = np.zeros((rows, columns), dtype=bool)
    occupied[row, col] = True
    return float(occupied.mean())


def target_transform(center_m, yaw_rad):
    """``cell -> target`` with +x along the length, +y along the width, +z up."""
    cosine = math.cos(yaw_rad)
    sine = math.sin(yaw_rad)
    return np.array([
        [cosine, -sine, 0.0, center_m[0]],
        [sine, cosine, 0.0, center_m[1]],
        [0.0, 0.0, 1.0, center_m[2]],
        [0.0, 0.0, 0.0, 1.0],
    ])


def detect_depth_target(
        depth_m, camera, cell_from_camera, *,
        roi=None, z_min_m=0.004, z_max_m=0.15, table_band_m=0.010,
        connect_px=2, top_band_m=0.010, min_points=200,
        min_bottom_m=0.030, min_depth_m=0.10, max_depth_m=5.0,
        scale=1.0, trim=0.002):
    """Measure the top-face rectangle of the object resting on the table.

    ``roi`` is an optional ``(x_min, x_max, y_min, y_max)`` cell-frame window.
    ``scale`` multiplies the raw depth values (the cell-consistent source
    calibration); pass 1.0 when ``depth_m`` is already metric.
    """
    depth = np.asarray(depth_m, dtype=np.float64) * float(scale)
    points_cam, uv, valid = backproject(
        depth, camera, min_depth_m=min_depth_m, max_depth_m=max_depth_m)
    points = to_cell(points_cam, cell_from_camera)
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    if roi is not None:
        x_min, x_max, y_min, y_max = roi
        in_roi = (x >= x_min) & (x <= x_max) & (y >= y_min) & (y <= y_max)
    else:
        in_roi = np.ones(len(points), dtype=bool)

    table = None
    try:
        table = fit_table(points[in_roi], table_band_m=table_band_m)
    except DepthTargetError:
        table = None

    candidate = in_roi & (z >= z_min_m) & (z <= z_max_m)
    if candidate.sum() < min_points:
        raise DepthTargetError(
            'only {} object points in the window'.format(int(candidate.sum())))

    image_mask = np.zeros((camera.height, camera.width), dtype=bool)
    image_mask[uv[candidate, 1], uv[candidate, 0]] = True
    grown = _dilate(image_mask, connect_px)
    labels, count = _label(grown)
    best = None
    for label in range(1, count + 1):
        cluster = labels == label
        cluster_points = candidate & cluster[
            uv[:, 1], uv[:, 0]]
        cluster_count = int(cluster_points.sum())
        if cluster_count < min_points:
            continue
        if best is None or cluster_count > best[0]:
            best = (cluster_count, label)
    if best is None:
        raise DepthTargetError('no cluster passed the point-count gate')
    cluster_count, label = best
    cluster_points = candidate & (labels[uv[:, 1], uv[:, 0]] == label)
    cluster_z = z[cluster_points]
    bottom = float(np.percentile(cluster_z, 5))
    if bottom > min_bottom_m:
        raise DepthTargetError(
            'cluster does not touch the table (p5 z {:.1f} mm)'.format(
                bottom * 1e3))
    top_threshold = float(np.percentile(cluster_z, 95)) - top_band_m
    top = cluster_points & (z >= top_threshold)
    top_xy = np.column_stack([x[top], y[top]])
    top_xy = _density_filter(top_xy)
    if len(top_xy) < min_points // 2:
        raise DepthTargetError('too few top-band points')
    rectangle = oriented_rectangle(top_xy)
    top_xyz = np.column_stack([x[top], y[top], z[top]])
    cluster_xyz = np.column_stack(
        [x[cluster_points], y[cluster_points], z[cluster_points]])
    refined = refine_target_pose(
        top_xy, top_xyz, cluster_xyz, rectangle,
        height_m=float(np.percentile(z[top], 95)),
        z_min_m=z_min_m, top_band_m=top_band_m, trim=trim)
    center = refined.center_m
    refined_rectangle = Rectangle2D(
        center=center[:2],
        length=refined.length_m,
        width=refined.width_m,
        yaw_rad=refined.yaw_rad,
        hull_points=rectangle.hull_points)
    top_spread = float(
        np.percentile(z[top], 95) - np.percentile(z[top], 5))
    boundary = _boundary_distance(top_xy, refined_rectangle) \
        if len(top_xy) else np.zeros(0)
    return DepthTarget(
        center_m=center,
        yaw_rad=refined.yaw_rad,
        length_m=refined.length_m,
        width_m=refined.width_m,
        height_m=refined.center_m[2],
        transform=target_transform(center, refined.yaw_rad),
        points=cluster_count,
        top_points=int(len(top_xy)),
        fill=_fill_fraction(top_xy, refined_rectangle),
        boundary_rms_m=float(np.sqrt(np.mean(boundary * boundary))),
        top_spread_m=top_spread,
        resolution=(camera.width, camera.height),
        table=table,
        top_plane=refined.top_plane,
        yaw_source=refined.yaw_source,
        wall_span_m=refined.wall_span_m,
        wall_rms_m=refined.wall_rms_m,
        edge_sides=refined.edge_sides)
