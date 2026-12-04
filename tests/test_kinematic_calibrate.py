"""Kinematic-calibration tests: synthetic parameter recovery."""

import math
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import kinematic_calibrate as kc  # noqa: E402

PI = math.pi
NOMINAL = [
    {'xyz': np.array([0.0, 0.0, 0.123]),
     'rpy': np.array([0.0, 0.0, PI])},
    {'xyz': np.array([0.0, 0.0, 0.0]),
     'rpy': np.array([-PI / 2, -3.005806, -PI])},
    {'xyz': np.array([0.28503, 0.0, 0.0]),
     'rpy': np.array([0.0, 0.0, 2.8380798])},
    {'xyz': np.array([0.27364, 0.0, 0.0]),
     'rpy': np.array([0.0, 0.0, 0.0806342])},
    {'xyz': np.array([0.07466, 0.0, 0.0]),
     'rpy': np.array([-PI / 2, PI / 2, 0.0])},
    {'xyz': np.array([0.0, -0.035, 0.0]),
     'rpy': np.array([PI / 2, 0.0, 0.0])},
]
TRUE_HANDEYE = np.array([
    [0.9970785, 0.0712695, 0.0274781, -0.0100956],
    [-0.0761588, 0.9000415, 0.4290981, -0.0584077],
    [0.0058502, -0.4299372, 0.9028398, 0.0377085],
    [0.0, 0.0, 0.0, 1.0],
])
TRUE_BOARD = np.eye(4)
TRUE_BOARD[:3, 3] = [0.40, -0.07, 0.04]
TRUE_ZEROS = np.radians([0.5, -1.0, 1.5, -0.8, 0.6, -0.4])
TRUE_DELTAS = np.array([0.002, -0.003, 0.0015, -0.001, 0.002])


def synthetic_poses(count=10, seed=5):
    rng = np.random.default_rng(seed)
    poses = []
    for _ in range(count):
        joints = np.radians([
            rng.uniform(-30.0, 30.0), rng.uniform(40.0, 100.0),
            rng.uniform(-100.0, -40.0), rng.uniform(50.0, 90.0),
            rng.uniform(-20.0, 20.0), rng.uniform(-30.0, 30.0)])
        true_flange = kc.fk(joints, NOMINAL, TRUE_ZEROS, TRUE_DELTAS)
        cam_board = np.linalg.inv(true_flange @ TRUE_HANDEYE) @ TRUE_BOARD
        poses.append({
            'joints_deg': [float(value) for value in np.degrees(joints)],
            'T_cam_board': [float(value) for value in cam_board.reshape(-1)],
        })
    return poses


def test_fit_recovers_the_pose_model():
    poses = synthetic_poses()
    result, _ = kc.fit(poses, NOMINAL, TRUE_HANDEYE)
    assert result['after']['position_mm'] < 0.5
    assert result['after']['rotation_deg'] < 0.2
    assert result['after']['position_mm'] <= result['before']['position_mm']
    # The fitted zeros should be close to the synthetic offsets up to gauge
    # (the board and hand-eye absorb a global rotation/translation).
    recovered = np.radians(np.asarray(result['zeros_deg']))
    assert np.max(np.abs(recovered - TRUE_ZEROS)) < np.radians(1.0)


def test_fit_tolerates_a_handeye_offset():
    poses = synthetic_poses()
    offset = np.eye(4)
    offset[:3, 3] = [0.015, -0.020, 0.010]
    result, _ = kc.fit(poses, NOMINAL, TRUE_HANDEYE @ offset)
    assert result['after']['position_mm'] < 1.0
    assert result['after']['rotation_deg'] < 0.3


def test_holdout_predicts_a_pose_it_was_not_fitted_on():
    poses = synthetic_poses(count=9)
    holdout = kc.leave_one_out(poses, NOMINAL, TRUE_HANDEYE)
    assert len(holdout) == 9
    assert max(item['position_mm'] for item in holdout) < 5.0
    assert max(item['rotation_deg'] for item in holdout) < 1.0


def test_fit_needs_enough_poses():
    with pytest.raises(Exception):
        kc.fit(synthetic_poses(count=4), NOMINAL, TRUE_HANDEYE)


def test_board_fixed_removes_the_translation_gauge():
    """A fixed board pose keeps the chain anchored instead of drifting with it."""
    links = NOMINAL
    handeye = np.eye(4)
    handeye[:3, 3] = [0.01, -0.05, 0.03]
    board = np.eye(4)
    board[:3, 3] = [0.30, 0.02, 0.017]
    board[:3, :3] = kc._rotation([0.0, 0.0, math.radians(3.0)])
    # Synthetic rows that the fixed board explains exactly.
    poses = []
    for joints in ([0, 80, -100, 89, 3, 2], [10, 82, -95, 85, 5, -10],
                   [0, 78, -102, 60, 2, 20], [-12, 81, -98, 70, 4, 8],
                   [6, 83, -101, 65, 1, -6]):
        joints_rad = np.radians(np.asarray(joints, dtype=np.float64))
        flange = kc.fk(joints_rad, links, np.zeros(6), np.zeros(5))
        cam_board = np.linalg.inv(flange @ handeye) @ board
        poses.append({
            'joints_deg': joints,
            'T_cam_board': cam_board.reshape(-1).tolist(),
        })
    result, _ = kc.fit(poses, links, handeye, board_fixed=board)
    assert result['board_fixed'] is True
    assert result['poses'] == len(poses)
    assert np.allclose(np.asarray(result['T_base_board']).reshape(4, 4),
                       board, atol=1e-9)
    assert result['after']['position_mm'] <= 1e-3


def test_two_board_groups_keep_each_placement_free():
    """A second placement is its own board; fixing one must not bend the other."""
    import numpy as np

    links = NOMINAL
    handeye = np.eye(4)
    handeye[:3, 3] = [0.01, -0.05, 0.03]
    board_a = np.eye(4)
    board_a[:3, 3] = [0.30, 0.02, 0.017]
    board_a[:3, :3] = kc._rotation([0.0, 0.0, math.radians(3.0)])
    board_b = np.eye(4)
    board_b[:3, 3] = [0.36, -0.06, 0.002]
    board_b[:3, :3] = kc._rotation([0.0, 0.0, math.radians(87.0)])
    joints = ([0, 80, -100, 89, 3, 2], [10, 82, -95, 85, 5, -10],
              [0, 78, -102, 60, 2, 20], [-12, 81, -98, 70, 4, 8],
              [6, 83, -101, 65, 1, -6])
    poses = []
    for group, board in ((0, board_a), (1, board_b)):
        for values in joints:
            flange = kc.fk(np.radians(np.asarray(values, dtype=np.float64)),
                           links, np.zeros(6), np.zeros(5))
            cam_board = np.linalg.inv(flange @ handeye) @ board
            poses.append({'joints_deg': values,
                          'T_cam_board': cam_board.reshape(-1).tolist(),
                          'board_group': group})
    result, _ = kc.fit(poses, links, handeye,
                       boards_fixed={1: board_b})
    assert result['board_groups'] == [0, 1]
    assert result['fixed_groups'] == [1]
    assert np.allclose(np.asarray(result['boards']['1']).reshape(4, 4),
                       board_b, atol=1e-9)
    assert np.allclose(np.asarray(result['boards']['0']).reshape(4, 4),
                       board_a, atol=1e-6)
    assert result['after']['position_mm'] <= 1e-2
