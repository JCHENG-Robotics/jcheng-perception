"""Planar target pose tests: homography, cell composition and the table plane.

The synthetic projections use the measured top-camera intrinsics and the
registered ``cell -> camera_color_optical_frame`` transform, so the numbers are
the ones the real cell will use. No OpenCV and no device access.
"""

import json
import math

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import load_cell_frame, transform_between
from jcheng_perception_core.target_pose import (
    TargetPoseError,
    homography,
    planar_target,
    pose_from_homography,
    table_point,
)

EVIDENCE = REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
SQUARE_M = 0.017
COLS, ROWS = 11, 8

CAMERA_MATRIX = np.array(
    json.loads((EVIDENCE / 'top_intrinsics_result.json').read_text())['K'])
CELL_FROM_CAMERA = transform_between(
    load_cell_frame(CONFIG), 'cell', 'camera_color_optical_frame')


def object_points():
    """Return the inner-corner grid centred on the board frame.

    Rows run as OpenCV detects them (top of the image first); y is flipped so
    the board normal points up, toward the camera, when the board lies flat.
    """
    return np.array([
        [(column - (COLS - 1) / 2.0) * SQUARE_M,
         -(row - (ROWS - 1) / 2.0) * SQUARE_M,
         0.0]
        for row in range(ROWS)
        for column in range(COLS)
    ])


def board_transform(center=(0.40, 0.0, 0.009), yaw=0.2):
    """Return a flat board pose in the cell frame."""
    cosine, sine = math.cos(yaw), math.sin(yaw)
    transform = np.eye(4)
    transform[:3, :3] = [[cosine, -sine, 0.0], [sine, cosine, 0.0],
                         [0.0, 0.0, 1.0]]
    transform[:3, 3] = center
    return transform


def project(transform, points):
    """Project target-frame points into the image with the measured camera."""
    camera_from_target = np.linalg.inv(CELL_FROM_CAMERA) @ transform
    camera_points = (
        camera_from_target @ np.c_[points, np.ones(len(points))].T).T[:, :3]
    pixels = (CAMERA_MATRIX @ camera_points.T).T
    return pixels[:, :2] / pixels[:, 2:3]


def rotation_error_deg(left, right):
    """Return the geodesic angle between two rotations in degrees."""
    cosine = (np.trace(left.T @ right) - 1.0) / 2.0
    return math.degrees(math.acos(float(np.clip(cosine, -1.0, 1.0))))


def test_planar_target_recovers_a_synthetic_board():
    truth = board_transform()
    image = project(truth, object_points())
    result = planar_target(object_points(), image, CAMERA_MATRIX,
                           CELL_FROM_CAMERA)
    assert result.corners == COLS * ROWS
    assert result.reprojection_rms_px < 1e-5
    assert np.linalg.norm(result.center_m - truth[:3, 3]) < 1e-6
    assert rotation_error_deg(result.transform[:3, :3],
                              truth[:3, :3]) < 1e-4
    assert np.linalg.det(result.transform[:3, :3]) == pytest.approx(
        1.0, abs=1e-9)


def test_planar_target_stays_sub_millimetre_with_corner_noise():
    truth = board_transform(center=(0.42, -0.05, 0.009), yaw=-0.4)
    image = project(truth, object_points())
    generator = np.random.default_rng(11)
    center_errors = []
    rotation_errors = []
    for _ in range(100):
        noisy = image + generator.normal(0.0, 0.3, image.shape)
        result = planar_target(object_points(), noisy, CAMERA_MATRIX,
                               CELL_FROM_CAMERA)
        center_errors.append(
            np.linalg.norm(result.center_m - truth[:3, 3]) * 1e3)
        rotation_errors.append(
            rotation_error_deg(result.transform[:3, :3], truth[:3, :3]))
    assert np.median(center_errors) < 1.0
    assert np.percentile(center_errors, 95) < 2.5
    assert np.percentile(rotation_errors, 95) < 1.5


def test_table_point_recovers_a_known_position_on_the_table():
    truth = np.array([0.42, -0.07, 0.0])
    camera_point = np.linalg.inv(CELL_FROM_CAMERA) @ np.r_[truth, 1.0]
    pixel = CAMERA_MATRIX @ camera_point[:3]
    u, v = pixel[0] / pixel[2], pixel[1] / pixel[2]
    recovered = table_point(u, v, CAMERA_MATRIX, CELL_FROM_CAMERA)
    assert np.linalg.norm(recovered - truth) < 1e-9


def test_table_point_rejects_a_ray_parallel_to_the_plane():
    # Rotate the camera so its optical axis is horizontal; the principal-point
    # ray then has no z component in the cell frame.
    cell_from_camera = np.eye(4)
    cell_from_camera[:3, :3] = [[1.0, 0.0, 0.0],
                                [0.0, 0.0, -1.0],
                                [0.0, 1.0, 0.0]]
    u, v = CAMERA_MATRIX[0, 2], CAMERA_MATRIX[1, 2]
    with pytest.raises(TargetPoseError, match='parallel'):
        table_point(u, v, CAMERA_MATRIX, cell_from_camera, plane_z_m=0.0)


def test_homography_rejects_degenerate_correspondences():
    points = object_points()
    image = project(board_transform(), points)
    with pytest.raises(TargetPoseError, match='at least 4'):
        homography(points[:3], image[:3])
    collinear = np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0],
                          [0.02, 0.0, 0.0], [0.03, 0.0, 0.0]])
    with pytest.raises(TargetPoseError, match='collinear'):
        homography(collinear, image[:4])
    off_plane = points.copy()
    off_plane[0, 2] = 0.01
    with pytest.raises(TargetPoseError, match='marker plane'):
        homography(off_plane, image)


def test_pose_rejects_a_non_rigid_cell_transform():
    broken = np.eye(4)
    broken[0, 0] = 2.0
    with pytest.raises(TargetPoseError, match='orthonormal'):
        planar_target(object_points(), project(board_transform(), object_points()),
                      CAMERA_MATRIX, broken)


def test_homography_and_pose_are_consistent():
    truth = board_transform(center=(0.35, 0.10, 0.009), yaw=0.7)
    image = project(truth, object_points())
    matrix = homography(object_points(), image)
    assert matrix.shape == (3, 3)
    camera_from_target = pose_from_homography(matrix, CAMERA_MATRIX)
    assert camera_from_target[2, 3] > 0.0
    assert np.linalg.det(camera_from_target[:3, :3]) == pytest.approx(
        1.0, abs=1e-9)
