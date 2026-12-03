"""Hand-eye calibration tests: synthetic TSAI recovery and pose loading."""

import json
import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import handeye_calibrate  # noqa: E402


def hom(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation, dtype=np.float64)
    return matrix


def rot_x(deg):
    angle = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(angle), -math.sin(angle)],
                     [0, math.sin(angle), math.cos(angle)]])


def rot_y(deg):
    angle = math.radians(deg)
    return np.array([[math.cos(angle), 0, math.sin(angle)], [0, 1, 0],
                     [-math.sin(angle), 0, math.cos(angle)]])


def rot_z(deg):
    angle = math.radians(deg)
    return np.array([[math.cos(angle), -math.sin(angle), 0],
                     [math.sin(angle), math.cos(angle), 0], [0, 0, 1]])


def rotation_error_deg(first, second):
    delta = first.T @ second
    cosine = (np.trace(delta) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def synthetic_poses(count=6):
    true_rotation = rot_z(5.0) @ rot_y(10.0) @ rot_x(20.0)
    true_translation = np.array([0.010, -0.050, 0.040])
    flange_cam = hom(true_rotation, true_translation)
    base_board = hom(rot_z(15.0), [0.40, -0.07, 0.04])
    poses = []
    for index in range(count):
        base_flange = hom(
            rot_z(8.0 * index) @ rot_y(-6.0 * index) @ rot_x(4.0 * index),
            [0.30 + 0.01 * index, -0.05 + 0.012 * index,
             0.20 + 0.008 * index])
        cam_board = np.linalg.inv(base_flange @ flange_cam) @ base_board
        poses.append({
            'T_base_flange': base_flange.tolist(),
            'T_cam_board': cam_board.tolist(),
        })
    return poses, flange_cam


def test_calibrate_recovers_a_synthetic_hand_eye():
    poses, flange_cam = synthetic_poses()
    result = handeye_calibrate.calibrate_from_poses(poses, None)
    recovered = np.asarray(result['T_flange_cam']).reshape(4, 4)
    assert np.linalg.norm(recovered[:3, 3] - flange_cam[:3, 3]) < 1e-3
    assert rotation_error_deg(
        recovered[:3, :3], flange_cam[:3, :3]) < 0.5
    assert result['board_base_max_spread_mm'] < 0.1
    assert result['axis_tilt_from_flange_z_deg'] > 20.0


def test_calibrate_needs_three_poses():
    poses, _ = synthetic_poses(count=2)
    with pytest.raises(handeye_calibrate.HandEyeError):
        handeye_calibrate.calibrate_from_poses(poses, None)


def test_load_poses_reads_jsonl(tmp_path):
    path = tmp_path / 'poses.jsonl'
    path.write_text(json.dumps({'index': 1, 'path': 'wrist.png',
                                'joints_deg': [0, 90, -60, 60, 0, 0]}) + '\n',
                    encoding='utf-8')
    rows = handeye_calibrate.load_poses(str(path))
    assert rows[0]['index'] == 1
    assert len(rows[0]['joints_deg']) == 6


def test_calibrate_dir_filters_by_reprojection(tmp_path):
    poses, _ = synthetic_poses(count=5)
    rows = []
    for index, pose in enumerate(poses):
        row = {'index': index, 'joints_deg': [0.0] * 6,
               'T_base_flange': pose['T_base_flange'],
               'T_cam_board': pose['T_cam_board'],
               'reproj_px': 0.2 if index < 4 else 5.0}
        rows.append(row)
    (tmp_path / 'pnp.jsonl').write_text(
        '\n'.join(json.dumps(row) for row in rows) + '\n', encoding='utf-8')
    result = handeye_calibrate.calibrate_dir(
        str(tmp_path), None, 'handeye_result.json')
    assert result['frames_used'] == 4
    assert result['rejected_reproj'] == 1
    assert (tmp_path / 'handeye_result.json').exists()
