"""Touch-point rigid fit tests for the cell frame registry."""

import json
import math
import subprocess
import sys

import numpy as np
import pytest
import yaml

from helpers import REPO_ROOT
from jcheng_perception_core.cell_fit import (
    CellFitError,
    TouchPoint,
    fit_cell_transform,
    load_touch_points,
)
from jcheng_perception_core.cell_frame import SCHEMA, parse_cell_frame

BASE_POINTS = np.array([
    [0.30, 0.10, 0.05],
    [0.45, 0.12, 0.06],
    [0.38, 0.30, 0.05],
    [0.32, 0.18, 0.20],
    [0.55, 0.25, 0.10],
    [0.25, 0.40, 0.15],
    [0.60, 0.05, 0.25],
    [0.40, 0.35, 0.30],
])


def _rotation():
    """Return a non-trivial rotation for the synthetic cell."""
    yaw = math.radians(20.0)
    pitch = math.radians(-5.0)
    rz = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw), math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0],
    ])
    ry = np.array([
        [math.cos(pitch), 0.0, math.sin(pitch)],
        [0.0, 1.0, 0.0],
        [-math.sin(pitch), 0.0, math.cos(pitch)],
    ])
    return rz @ ry


def _known_transform():
    """Return the synthetic ``T_cell_base``."""
    matrix = np.eye(4)
    matrix[:3, :3] = _rotation()
    matrix[:3, 3] = [0.40, -0.20, 0.70]
    return matrix


def _points(base, cell, start=0):
    """Build TouchPoint objects from paired arrays."""
    return [
        TouchPoint(cell=cell[index], base=base[index], label='p{}'.format(
            start + index))
        for index in range(base.shape[0])
    ]


def _write_input(tmp_path, points, holdout=None):
    """Write a touch-point JSON file and return its path."""
    document = {
        'unit': 'm',
        'points': [
            {
                'label': point.label,
                'cell': point.cell.tolist(),
                'base': point.base.tolist(),
            }
            for point in points
        ],
    }
    if holdout:
        document['holdout'] = [
            {
                'label': point.label,
                'cell': point.cell.tolist(),
                'base': point.base.tolist(),
            }
            for point in holdout
        ]
    path = tmp_path / 'touch_points.json'
    path.write_text(json.dumps(document), encoding='utf-8')
    return str(path)


def test_fit_recovers_known_transform():
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    points = _points(BASE_POINTS, cell)
    result = fit_cell_transform(points)
    assert np.allclose(result.matrix, transform, atol=1e-9)
    assert result.translation_rms_mm < 1e-9
    assert result.translation_max_mm < 1e-9
    assert result.samples == BASE_POINTS.shape[0]
    assert result.holdout_samples == 0
    assert result.holdout_max_mm is None


def test_fit_scores_holdout_points():
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    points = _points(BASE_POINTS[:6], cell[:6])
    holdout = _points(BASE_POINTS[6:], cell[6:])
    result = fit_cell_transform(points, holdout)
    assert result.holdout_samples == 2
    assert result.holdout_rms_mm < 1e-9
    assert result.holdout_max_mm < 1e-9
    assert np.allclose(result.matrix, transform, atol=1e-9)


def test_fit_tolerates_small_noise():
    transform = _known_transform()
    rng = np.random.default_rng(7)
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    cell = cell + rng.normal(0.0, 0.0005, cell.shape)
    points = _points(BASE_POINTS[:6], cell[:6])
    holdout = _points(BASE_POINTS[6:], cell[6:])
    result = fit_cell_transform(points, holdout)
    assert np.allclose(result.matrix[:3, 3], transform[:3, 3], atol=0.002)
    assert 0.0 < result.translation_rms_mm < 2.0
    assert result.holdout_max_mm < 5.0
    assert result.rotation_rms_deg > 0.0


def test_collinear_points_rejected():
    base = np.array([[0.1 * index, 0.0, 0.0] for index in range(6)])
    points = _points(base, base)
    with pytest.raises(CellFitError, match='collinear'):
        fit_cell_transform(points)


def test_too_few_points_rejected():
    points = _points(BASE_POINTS[:2], BASE_POINTS[:2])
    with pytest.raises(CellFitError, match='at least 3'):
        fit_cell_transform(points)


def test_load_touch_points_requires_metres(tmp_path):
    path = tmp_path / 'mm.json'
    path.write_text(json.dumps({'unit': 'mm', 'points': []}), encoding='utf-8')
    with pytest.raises(CellFitError, match='unit must be "m"'):
        load_touch_points(str(path))


def test_load_touch_points_reads_labels_and_holdout(tmp_path):
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    points = _points(BASE_POINTS[:6], cell[:6])
    holdout = _points(BASE_POINTS[6:], cell[6:], start=6)
    path = _write_input(tmp_path, points, holdout)
    loaded_points, loaded_holdout = load_touch_points(path)
    assert len(loaded_points) == 6
    assert len(loaded_holdout) == 2
    assert loaded_points[0].label == 'p0'
    assert loaded_holdout[0].label == 'p6'
    assert np.allclose(loaded_points[0].cell, cell[0])


def test_cli_fit_touch_json(tmp_path):
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    path = _write_input(
        tmp_path, _points(BASE_POINTS[:6], cell[:6]),
        _points(BASE_POINTS[6:], cell[6:]))
    script = REPO_ROOT / 'scripts' / 'cell_frame.py'
    completed = subprocess.run(
        [sys.executable, str(script), '--json', 'fit-touch', '--input', path],
        capture_output=True, text=True, check=False)
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    assert payload['samples'] == 6
    assert payload['holdout']['samples'] == 2
    assert np.allclose(np.asarray(payload['matrix']), transform, atol=1e-9)


def test_cli_emit_edge_builds_a_valid_registry(tmp_path):
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    path = _write_input(
        tmp_path, _points(BASE_POINTS[:6], cell[:6]),
        _points(BASE_POINTS[6:], cell[6:]))
    script = REPO_ROOT / 'scripts' / 'cell_frame.py'
    completed = subprocess.run(
        [sys.executable, str(script), 'fit-touch', '--input', path,
         '--emit-edge', '--calibration-id', 'calib_cell_to_base_synthetic',
         '--date', '2026-11-29',
         '--evidence', 'evidence/calibration_20261129_cell_frame/README.md'],
        capture_output=True, text=True, check=False)
    assert completed.returncode == 0, completed.stderr
    edge = yaml.safe_load(completed.stdout)[0]
    document = {
        'schema': SCHEMA,
        'cell': {
            'id': 'cell_synthetic',
            'root_frame': 'cell',
            'base_frame': 'base_link',
            'basis': 'measured',
        },
        'transforms': [edge],
    }
    registry = parse_cell_frame(document)
    assert registry.complete is True
    assert registry.edges[0].verification == 'Partially verified'
    assert np.allclose(registry.edges[0].matrix, transform, atol=1e-9)


def test_cli_emit_edge_requires_holdout(tmp_path):
    transform = _known_transform()
    cell = (BASE_POINTS @ transform[:3, :3].T) + transform[:3, 3]
    path = _write_input(tmp_path, _points(BASE_POINTS, cell))
    script = REPO_ROOT / 'scripts' / 'cell_frame.py'
    completed = subprocess.run(
        [sys.executable, str(script), 'fit-touch', '--input', path,
         '--emit-edge', '--calibration-id', 'calib', '--date', '2026-11-29',
         '--evidence', 'evidence/calibration/x/README.md'],
        capture_output=True, text=True, check=False)
    assert completed.returncode == 1
    assert 'without hold-out' in completed.stderr
