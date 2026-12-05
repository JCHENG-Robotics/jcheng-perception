"""Multi-point top-camera calibration: raw detection, fit report and gates."""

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
SCRIPT = REPO_ROOT / 'scripts' / 'top_calib_multipoint.py'
FRAME = 'camera_color_optical_frame'
LENGTH_M = 0.128
WIDTH_M = 0.086
HEIGHT_M = 0.017


def _camera():
    """Return ``(K, D, resolution, T_cell_camera)`` from the registry."""
    payload = json.loads(INTRINSICS.read_text(encoding='utf-8'))
    registry = load_cell_frame(CONFIG)
    transform = transform_between(registry, 'cell', FRAME)
    return (np.array(payload['K']), np.array(payload['D']),
            tuple(payload['resolution']), transform)


def _render(camera_matrix, transform, pose, path):
    """Draw the tray footprint at a cell pose and save it as a PNG."""
    xx, yy, yaw_deg = pose
    homography = projection_homography(camera_matrix, transform, HEIGHT_M)
    angle = math.radians(yaw_deg)
    rotation = np.array([
        [math.cos(angle), -math.sin(angle)],
        [math.sin(angle), math.cos(angle)]])
    local = np.array([
        [-LENGTH_M / 2, -WIDTH_M / 2], [LENGTH_M / 2, -WIDTH_M / 2],
        [LENGTH_M / 2, WIDTH_M / 2], [-LENGTH_M / 2, WIDTH_M / 2]])
    corners = local @ rotation.T + [xx, yy]
    pixels = np.round(project_plane_points(corners, homography)).astype(int)
    image = np.full((480, 640), 235, dtype=np.uint8)
    cv2.fillConvexPoly(image, pixels, 120)
    cv2.polylines(image, [pixels], True, 40, 2)
    for fraction in np.linspace(-0.5, 0.5, 6):
        start = np.array([-LENGTH_M / 2, fraction * WIDTH_M]) @ rotation.T \
            + [xx, yy]
        end = np.array([LENGTH_M / 2, fraction * WIDTH_M]) @ rotation.T \
            + [xx, yy]
        cv2.line(
            image,
            tuple(np.round(project_plane_points([start], homography)[0])
                  .astype(int)),
            tuple(np.round(project_plane_points([end], homography)[0])
                  .astype(int)),
            150, 1)
    assert cv2.imwrite(str(path), image)


def _manifest(tmp_path, poses, roles=None, heights=None):
    """Write one rendered pose per entry plus a manifest; return its path."""
    camera_matrix, _, _, transform = _camera()
    samples = []
    roles = roles or ['fit'] * len(poses)
    heights = heights or [None] * len(poses)
    for index, pose in enumerate(poses):
        image = tmp_path / 'top_{}.png'.format(index)
        _render(camera_matrix, transform, pose, image)
        samples.append({
            'id': 'p{}'.format(index),
            'image': str(image),
            'seed_m': [pose[0], pose[1]],
            'seed_yaw_deg': pose[2],
            'truth_m': [pose[0], pose[1]],
            'truth_yaw_deg': pose[2],
            'truth_source': 'touch_point',
            'role': roles[index],
            'tray_height_m': heights[index],
            'note': 'synthetic',
        })
    import yaml
    path = tmp_path / 'samples.yaml'
    path.write_text(
        yaml.safe_dump({'schema': 'jcheng.perception.top_calib_samples.v1',
                        'frame': FRAME, 'samples': samples},
                       sort_keys=False),
        encoding='utf-8')
    return path


def test_cli_reports_raw_detections_and_a_fit(tmp_path):
    """The tool must not apply the registered bias to its inputs."""
    poses = [(0.21, 0.10, 5.0), (0.35, -0.005, -2.1), (0.25, 0.18, 12.0)]
    manifest = _manifest(tmp_path, poses)
    report_path = tmp_path / 'report.json'
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--samples', str(manifest),
         '--out', str(report_path)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=120)
    assert completed.returncode == 0, completed.stderr
    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert report['frame'] == FRAME
    assert report['registered_view_bias_m'] is None
    assert len(report['samples']) == 3
    for row in report['samples']:
        # the raw detector recovers the drawn pose; with the bias applied the
        # x error would be ~25 mm instead of a few mm
        assert row['raw_error_mm'] < 8.0
        assert row['registered_error_mm'] is None
        assert row['truth_source'] == 'touch_point'
    assert 'translation' in report['fits']
    assert report['recommendation']['model'] in (
        'translation', 'similarity', 'inconclusive')
    assert report['recommendation']['reasons']


def test_cli_refuses_a_partial_set(tmp_path):
    import yaml
    manifest = _manifest(tmp_path, [(0.21, 0.10, 5.0)])
    payload = yaml.safe_load(manifest.read_text(encoding='utf-8'))
    payload['samples'].append({
        'id': 'missing', 'image': str(tmp_path / 'nope.png'),
        'seed_m': [0.3, 0.0], 'truth_m': [0.3, 0.0],
        'truth_source': 'touch_point'})
    manifest.write_text(yaml.safe_dump(payload, sort_keys=False),
                        encoding='utf-8')
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--samples', str(manifest)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=120)
    assert completed.returncode == 2
    assert 'refusing to fit a partial set' in completed.stderr


def test_cli_rejects_a_bad_manifest(tmp_path):
    path = tmp_path / 'bad.yaml'
    path.write_text(
        'schema: jcheng.perception.top_calib_samples.v1\n'
        'samples:\n'
        '  - id: p1\n'
        '    image: x.png\n'
        '    seed_m: [0.2, 0.1]\n'
        '    truth_m: [0.2, 0.1]\n'
        '    truth_source: guess\n', encoding='utf-8')
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--samples', str(path)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=60)
    assert completed.returncode != 0
    assert 'truth_source' in completed.stderr


def test_cli_scores_validation_points(tmp_path):
    """Fit points and validation points are separated and both reported."""
    poses = [(0.21, 0.10, 5.0), (0.28, -0.06, 3.0),
             (0.35, -0.005, -2.1), (0.25, 0.18, 12.0)]
    roles = ['fit', 'fit', 'fit', 'validation']
    manifest = _manifest(tmp_path, poses, roles)
    report_path = tmp_path / 'report.json'
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--samples', str(manifest),
         '--out', str(report_path), '--truth-sigma-mm', '5'],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=120)
    assert completed.returncode == 0, completed.stderr
    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert report['fit_samples'] == ['p0', 'p1', 'p2']
    assert report['holdout_samples'] == ['p3']
    assert report['holdout'] is not None
    assert report['holdout']['samples'] == 1
    assert 'max_mm' in report['holdout']


def test_cli_fits_the_plane_height_when_samples_record_it(tmp_path):
    """All-flat samples at their own height must give delta ~ 0."""
    poses = [(0.21, 0.10, 5.0), (0.28, -0.06, 3.0), (0.35, -0.005, -2.1)]
    heights = [0.017, 0.017, 0.017]      # rendered at exactly this plane
    manifest = _manifest(tmp_path, poses, heights=heights)
    report_path = tmp_path / 'report.json'
    completed = subprocess.run(
        [sys.executable, str(SCRIPT), '--samples', str(manifest),
         '--top-height-m', '0.017', '--out', str(report_path)],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=120)
    assert completed.returncode == 0, completed.stderr
    report = json.loads(report_path.read_text(encoding='utf-8'))
    assert report['height_fit'] is not None
    assert abs(report['height_fit']['delta_m']) < 0.005
    assert report['height_fit']['h_effective_m'] == pytest.approx(
        0.017, abs=0.005)
