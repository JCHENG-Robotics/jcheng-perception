"""Planar target pose in the cell frame (no ROS, no OpenCV).

A planar marker (chessboard, ArUco board or any coplanar fiducial) gives 2D-3D
correspondences on its own ``z=0`` plane. The homography from marker
coordinates to undistorted pinhole pixels decomposes with the camera matrix
into ``T_camera_marker``; composing with the registered ``T_cell_camera`` gives
the target in the cell frame.

Distortion removal and corner detection stay in the caller: this module works
on undistorted pinhole pixels so the geometry can be tested without OpenCV and
reused by the ROS-free transport client.

Conventions match :mod:`jcheng_perception_core.geometry`:
``p_parent = T_parent_child @ p_child``, row-major 4x4.
"""

import dataclasses
import math

import numpy as np


class TargetPoseError(ValueError):
    """Raised when a planar target cannot produce a trustworthy pose."""


@dataclasses.dataclass(frozen=True)
class PlanarTarget:
    """A solved planar target in the cell frame."""

    transform: np.ndarray
    center_m: np.ndarray
    reprojection_rms_px: float
    corners: int


def _array(value, name):
    """Return a finite float array or raise."""
    try:
        array = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise TargetPoseError('{} must be numeric'.format(name)) from error
    if not np.all(np.isfinite(array)):
        raise TargetPoseError('{} must be finite'.format(name))
    return array


def _matrix(value, shape, name):
    """Return a finite matrix of the expected shape or raise."""
    matrix = _array(value, name)
    if matrix.shape != shape:
        raise TargetPoseError(
            '{} must have shape {}, got {}'.format(
                name, shape, matrix.shape))
    return matrix


def _point_array(value, columns, name):
    """Return finite NxC points or raise."""
    points = _array(value, name)
    if points.ndim != 2 or points.shape[1] != columns:
        raise TargetPoseError(
            '{} must be Nx{}, got {}'.format(name, columns, points.shape))
    return points


def _require_non_collinear(points, name):
    """Raise when the points do not span a plane in 2D."""
    centred = points - points.mean(axis=0)
    singular = np.linalg.svd(centred, compute_uv=False)
    if len(singular) < 2 or singular[1] <= 1e-9 * max(singular[0], 1e-12):
        raise TargetPoseError('{} are collinear'.format(name))


def homography(object_points, image_points):
    """Return the homography mapping marker (x, y) to image (u, v).

    The DLT is solved on Hartley-normalised points; at least four
    correspondences are required, and collinear configurations are rejected.
    """
    object_points = _point_array(object_points, 3, 'object_points')
    image_points = _point_array(image_points, 2, 'image_points')
    if len(object_points) != len(image_points):
        raise TargetPoseError(
            'object and image point counts differ: {} vs {}'.format(
                len(object_points), len(image_points)))
    if len(object_points) < 4:
        raise TargetPoseError(
            'at least 4 planar points are required, got {}'.format(
                len(object_points)))
    if np.abs(object_points[:, 2]).max() > 1e-9:
        raise TargetPoseError('object points must lie on the z=0 marker plane')
    _require_non_collinear(object_points[:, :2], 'object_points')
    _require_non_collinear(image_points, 'image_points')

    def normalise(points):
        centroid = points.mean(axis=0)
        centred = points - centroid
        distance = math.sqrt(float(np.mean(np.sum(centred ** 2, axis=1))))
        if distance < 1e-12:
            raise TargetPoseError('points are coincident')
        scale = math.sqrt(2.0) / distance
        matrix = np.eye(3)
        matrix[0, 0] = scale
        matrix[1, 1] = scale
        matrix[0, 2] = -scale * centroid[0]
        matrix[1, 2] = -scale * centroid[1]
        return matrix

    def apply(matrix, points):
        return (matrix @ np.c_[points, np.ones(len(points))].T).T[:, :2]

    image_normal = normalise(image_points)
    object_normal = normalise(object_points[:, :2])
    image_h = apply(image_normal, image_points)
    object_h = apply(object_normal, object_points[:, :2])
    rows = []
    for (x, y), (u, v) in zip(object_h, image_h):
        rows.append([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u])
        rows.append([0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, -v])
    try:
        _, _, vt = np.linalg.svd(np.asarray(rows))
    except np.linalg.LinAlgError as error:
        raise TargetPoseError('homography SVD failed') from error
    matrix = vt[-1].reshape(3, 3)
    matrix = np.linalg.inv(image_normal) @ matrix @ object_normal
    if abs(matrix[2, 2]) < 1e-12:
        raise TargetPoseError('degenerate homography')
    return matrix / matrix[2, 2]


def pose_from_homography(matrix, camera_matrix):
    """Return ``T_camera_marker`` from a marker-plane homography.

    The decomposition ``H ~ K [r1 r2 t]`` is orthonormalised with an SVD; the
    sign is chosen so the marker origin is in front of the camera.
    """
    matrix = _matrix(matrix, (3, 3), 'homography')
    camera_matrix = _matrix(camera_matrix, (3, 3), 'camera_matrix')
    if abs(np.linalg.det(camera_matrix)) < 1e-12:
        raise TargetPoseError('camera matrix is singular')
    inverse = np.linalg.inv(camera_matrix)
    h1 = inverse @ matrix[:, 0]
    h2 = inverse @ matrix[:, 1]
    h3 = inverse @ matrix[:, 2]
    norm = (np.linalg.norm(h1) + np.linalg.norm(h2)) / 2.0
    if norm < 1e-12:
        raise TargetPoseError('degenerate homography scaling')
    scale = 1.0 / norm
    r1 = scale * h1
    r2 = scale * h2
    if scale * h3[2] < 0.0:
        r1, r2 = -r1, -r2
        translation = -scale * h3
    else:
        translation = scale * h3
    r3 = np.cross(r1, r2)
    rotation = np.c_[r1, r2, r3]
    try:
        left, _, right = np.linalg.svd(rotation)
    except np.linalg.LinAlgError as error:
        raise TargetPoseError('rotation SVD failed') from error
    rotation = left @ right
    if np.linalg.det(rotation) < 0.0:
        rotation = -rotation
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def planar_target(object_points, image_points, camera_matrix, cell_from_camera):
    """Solve a planar target in the cell frame.

    ``object_points`` are the marker coordinates (metres, z=0);
    ``image_points`` are the matching **undistorted** pixels. Returns the
    target transform, its origin in the cell frame and the reprojection RMS.
    """
    object_points = _point_array(object_points, 3, 'object_points')
    image_points = _point_array(image_points, 2, 'image_points')
    cell_from_camera = _matrix(cell_from_camera, (4, 4), 'cell_from_camera')
    rotation = cell_from_camera[:3, :3]
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6):
        raise TargetPoseError('cell_from_camera rotation is not orthonormal')
    if abs(np.linalg.det(rotation) - 1.0) > 1e-6:
        raise TargetPoseError('cell_from_camera rotation is not a proper rotation')
    matrix = homography(object_points, image_points)
    camera_from_target = pose_from_homography(matrix, camera_matrix)
    cell_from_target = cell_from_camera @ camera_from_target
    predicted = (camera_from_target
                 @ np.c_[object_points, np.ones(len(object_points))].T).T[:, :3]
    camera_matrix = _matrix(camera_matrix, (3, 3), 'camera_matrix')
    pixels = (camera_matrix @ predicted.T).T
    if np.any(pixels[:, 2] <= 1e-9):
        raise TargetPoseError('target point is not in front of the camera')
    pixels = pixels[:, :2] / pixels[:, 2:3]
    residual = pixels - image_points
    rms = math.sqrt(float(np.mean(np.sum(residual ** 2, axis=1))))
    return PlanarTarget(
        transform=cell_from_target,
        center_m=cell_from_target[:3, 3].copy(),
        reprojection_rms_px=rms,
        corners=len(object_points),
    )


def table_point(u, v, camera_matrix, cell_from_camera, plane_z_m=0.0):
    """Intersect the pixel ray with a horizontal plane in the cell frame.

    The top camera has no depth channel; when a target's height is known (a
    table-plane object), one undistorted pixel plus the plane height is enough
    to get its cell position. Returns the intersection point.
    """
    camera_matrix = _matrix(camera_matrix, (3, 3), 'camera_matrix')
    cell_from_camera = _matrix(cell_from_camera, (4, 4), 'cell_from_camera')
    ray = np.linalg.inv(camera_matrix) @ np.array([u, v, 1.0])
    direction = cell_from_camera[:3, :3] @ ray
    if abs(direction[2]) < 1e-9:
        raise TargetPoseError('pixel ray is parallel to the table plane')
    origin = cell_from_camera[:3, 3]
    distance = (plane_z_m - origin[2]) / direction[2]
    if distance <= 0.0:
        raise TargetPoseError('table plane is behind the camera')
    return origin + distance * direction
