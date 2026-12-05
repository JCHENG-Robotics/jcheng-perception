"""Study sample composition: wrist truth, seeded top fit, and the gates."""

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
from test_wrist_tray_truth import (  # noqa: E402
    HEIGHT_M as WRIST_HEIGHT_M,
    JOINTS,
    POSE,
    _camera_extrinsic,
)

SCRIPT = REPO_ROOT / 'scripts' / 'study_sample.py'
CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
TOP_INTRINSICS = (
    REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
    / 'top_intrinsics_result.json')
FRAME = 'camera_color_optical_frame'
TOP_HEIGHT_M = 0.017


def _render(path, transform, camera_matrix, height_m):
    homography = projection_homography(camera_matrix, transform, height_m)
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


def _pair(tmp_path):
    """Write a top image and a wrist image of the same tray pose."""
    registry = load_cell_frame(CONFIG)
    top_transform = transform_between(registry, 'cell', FRAME)
    payload = json.loads(TOP_INTRINSICS.read_text(encoding='utf-8'))
    top_k = np.array(payload['K'])
    top = tmp_path / 'top.png'
    # render the tray at its REAL top height; the study detects it at
    # TOP_HEIGHT_M, so the raw pose must come out shifted - that shift is the
    # signal the study measures
    _render(top, top_transform, top_k, WRIST_HEIGHT_M)
    wrist_payload = json.loads(
        (REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
         / 'wrist_intrinsics_result.json').read_text(encoding='utf-8'))
    wrist_k = np.array(wrist_payload['K'])
    wrist_image = tmp_path / 'wrist.png'
    _render(wrist_image, _camera_extrinsic(), wrist_k, WRIST_HEIGHT_M)
    return top, wrist_image


def _run(tmp_path, *extra):
    top, wrist_image = _pair(tmp_path)
    manifest = tmp_path / 'samples.yaml'
    return subprocess.run(
        [sys.executable, str(SCRIPT), '--manifest', str(manifest),
         '--id', 'F1', '--top-image', str(top),
         '--wrist-image', str(wrist_image),
         '--seed', str(POSE[0]), str(POSE[1]),
         '--joints', ','.join(str(v) for v in JOINTS),
         '--tray-height-m', str(WRIST_HEIGHT_M),
         '--top-height-m', str(TOP_HEIGHT_M), *extra],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=180), manifest


def test_writes_one_sample_with_wrist_truth(tmp_path):
    completed, manifest = _run(tmp_path)
    assert completed.returncode == 0, completed.stderr
    import yaml
    payload = yaml.safe_load(manifest.read_text(encoding='utf-8'))
    entry = payload['samples'][0]
    assert entry['id'] == 'F1'
    assert entry['truth_source'] == 'wrist_view'
    assert entry['role'] == 'fit'
    assert entry['tray_height_m'] == pytest.approx(WRIST_HEIGHT_M)
    assert entry['truth_m'][0] == pytest.approx(POSE[0], abs=0.008)
    # detecting at a plane below the real top reports a smaller x
    assert entry['truth_m'][0] - entry['seed_m'][0] > 0.010
    assert entry['top_seed_shift_mm'] > 10.0
    assert 'disagreement' in completed.stdout


def test_refuses_out_of_working_range(tmp_path):
    completed, _manifest = _run(
        tmp_path, '--joints', '0,50,-30,40,0,0')
    assert completed.returncode == 2
    assert 'outside the fitted' in completed.stderr


def test_refuses_a_duplicate_id(tmp_path):
    completed, manifest = _run(tmp_path)
    assert completed.returncode == 0, completed.stderr
    top, wrist_image = _pair(tmp_path)
    again = subprocess.run(
        [sys.executable, str(SCRIPT), '--manifest', str(manifest),
         '--id', 'F1', '--top-image', str(top),
         '--wrist-image', str(wrist_image),
         '--seed', str(POSE[0]), str(POSE[1]),
         '--joints', ','.join(str(v) for v in JOINTS),
         '--tray-height-m', str(WRIST_HEIGHT_M),
         '--top-height-m', str(TOP_HEIGHT_M)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=180)
    assert again.returncode == 2
    assert 'already exists' in again.stderr
