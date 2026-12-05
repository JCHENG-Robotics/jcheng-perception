"""Wrist-camera truth: compose the chain, render a tray, recover its pose."""

import json
import math
import subprocess
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT

cv2 = pytest.importorskip('cv2')

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    project_plane_points,
    projection_homography,
)

CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
KINEMATICS = REPO_ROOT / 'config' / 'wrist_kinematics_piper_x.yaml'
INTRINSICS = (
    REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
    / 'wrist_intrinsics_result.json')
SCRIPT = REPO_ROOT / 'scripts' / 'wrist_tray_truth.py'
JOINTS = [0.0, 80.0, -70.0, 88.0, 0.0, 0.0]
POSE = (0.10, 0.03, 3.0)
HEIGHT_M = 0.044


def _camera_extrinsic():
    """Compose the same chain the tool uses."""
    sys.path.insert(0, str(REPO_ROOT.parent / 'jcheng-system'
                           / 'ros2_ws' / 'src' / 'jcheng_system_core'))
    import jcheng_system_core.kinematics as kin
    registry = load_cell_frame(CONFIG)
    chain = kin.ArmChain.from_file(str(KINEMATICS))
    tool = {item.name: item for item in registry.tools}[
        'wrist_camera_left'].matrix
    base = transform_between(registry, 'cell', 'base_link')
    return (base @ kin.forward(chain, [math.radians(v) for v in JOINTS]) @ tool)


def _render(path):
    payload = json.loads(INTRINSICS.read_text(encoding='utf-8'))
    camera_matrix = np.array(payload['K'])
    homography = projection_homography(
        camera_matrix, _camera_extrinsic(), HEIGHT_M)
    angle = math.radians(POSE[2])
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    local = np.array([[-0.064, -0.043], [0.064, -0.043],
                      [0.064, 0.043], [-0.064, 0.043]])
    corners = local @ rotation.T + POSE[:2]
    pixels = np.round(project_plane_points(corners, homography)).astype(int)
    image = np.full((480, 640), 235, dtype=np.uint8)
    cv2.fillConvexPoly(image, pixels, 120)
    cv2.GaussianBlur(image, (3, 3), 0)
    assert cv2.imwrite(str(path), image)


def test_wrist_truth_recovers_a_rendered_tray(tmp_path):
    image = tmp_path / 'wrist.png'
    _render(image)
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--image', str(image),
         '--joints', ','.join(str(v) for v in JOINTS),
         '--seed', str(POSE[0]), str(POSE[1]),
         '--seed-yaw-deg', str(POSE[2]),
         '--height', str(HEIGHT_M), '--grid-mm', '6', '--json'],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=180)
    assert completed.returncode == 0, completed.stderr
    report = json.loads(completed.stdout)
    assert report['center_m'][0] == pytest.approx(POSE[0], abs=0.006)
    assert report['center_m'][1] == pytest.approx(POSE[1], abs=0.006)
    assert report['working_range_warnings'] == []
    assert report['edge_rms_mm'] < 2.5


def test_wrist_truth_warns_outside_the_fitted_range(tmp_path):
    image = tmp_path / 'wrist.png'
    _render(image)
    outside = [0.0, 50.0, -30.0, 40.0, 0.0, 0.0]
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--image', str(image),
         '--joints', ','.join(str(v) for v in outside),
         '--seed', str(POSE[0]), str(POSE[1]), '--height', str(HEIGHT_M),
         '--json'],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=180)
    # the fit may fail at that pose, but the warning must be emitted
    assert 'outside the fitted' in completed.stderr
