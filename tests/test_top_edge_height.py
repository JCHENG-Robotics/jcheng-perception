"""Edge-height solver: a synthetic tray drawn at a known plane must be found."""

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
INTRINSICS = (
    REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
    / 'top_intrinsics_result.json')
SCRIPT = REPO_ROOT / 'scripts' / 'top_edge_height.py'
FRAME = 'camera_color_optical_frame'
POSE = (0.25, 0.05, 4.0)
DRAWN_HEIGHT_M = 0.030


def _render_at(path, height_m):
    """Draw the tray footprint on a plane at ``height_m``."""
    payload = json.loads(INTRINSICS.read_text(encoding='utf-8'))
    camera_matrix = np.array(payload['K'])
    registry = load_cell_frame(CONFIG)
    transform = transform_between(registry, 'cell', FRAME)
    homography = projection_homography(camera_matrix, transform, height_m)
    angle = math.radians(POSE[2])
    rotation = np.array([[math.cos(angle), -math.sin(angle)],
                         [math.sin(angle), math.cos(angle)]])
    local = np.array([[-0.064, -0.043], [0.064, -0.043],
                      [0.064, 0.043], [-0.064, 0.043]])
    corners = local @ rotation.T + POSE[:2]
    pixels = np.round(project_plane_points(corners, homography)).astype(int)
    image = np.full((480, 640), 235, dtype=np.uint8)
    # smooth ramp instead of a hard edge: the detector samples gradients and a
    # 1-pixel step biases the fitted edge inwards
    cv2.fillConvexPoly(image, pixels, 120)
    image = cv2.GaussianBlur(image, (3, 3), 0)
    assert cv2.imwrite(str(path), image)


def test_solver_recovers_the_drawn_plane_height(tmp_path):
    image = tmp_path / 'top.png'
    _render_at(image, DRAWN_HEIGHT_M)
    report_path = tmp_path / 'report.json'
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--image', str(image),
         '--seed', str(POSE[0]), str(POSE[1]),
         '--seed-yaw-deg', str(POSE[2]),
         '--truth', str(POSE[0]), str(POSE[1]),
         '--truth-sigma-mm', '2', '--grid-mm', '10',
         '--h-min', '0.020', '--h-max', '0.040', '--h-step', '0.001',
         '--out', str(report_path)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=180)
    assert completed.returncode == 0, completed.stderr
    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert report['best_height_m'] == pytest.approx(DRAWN_HEIGHT_M, abs=0.003)
    assert report['best_error_mm']['norm'] < 3.0
    # the local slope is the sensitivity the height decision rests on
    assert abs(report['slopes_mm_per_mm']['x']) > 0.3
    assert report['height_sigma_mm'] is not None
    assert len(report['sweep']) >= 15
