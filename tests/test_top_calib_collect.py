"""Sample collection: raw pose, manifest append/replace and the safety gates."""

import subprocess
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT

cv2 = pytest.importorskip('cv2')

from test_top_calib_multipoint import _camera, _render  # noqa: E402

SCRIPT = REPO_ROOT / 'scripts' / 'top_calib_collect.py'
POSE = (0.25, 0.12, 4.0)


def _frame(tmp_path):
    camera_matrix, _, _, transform = _camera()
    path = tmp_path / 'top.png'
    _render(camera_matrix, transform, POSE, path)
    return path


def _run(*args):
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        capture_output=True, text=True, cwd=str(REPO_ROOT), timeout=120)


def _collect(tmp_path, manifest, sample_id='p1', *extra):
    frame = _frame(tmp_path)
    return _run(
        '--samples', str(manifest), '--id', sample_id, '--image', str(frame),
        '--seed', '0.25', '0.12', '--grid-mm', '3',
        '--truth', '0.25', '0.12', '--truth-source', 'touch_point', *extra)


def test_collect_writes_a_raw_sample(tmp_path):
    manifest = tmp_path / 'samples.yaml'
    completed = _collect(tmp_path, manifest)
    assert completed.returncode == 0, completed.stderr
    text = manifest.read_text(encoding='utf-8')
    assert 'schema: jcheng.perception.top_calib_samples.v1' in text
    assert 'id: p1' in text
    assert 'truth_source: touch_point' in text
    # the raw detector is close to the drawn pose; the registered bias is
    # deliberately not applied here
    assert 'dx=' in completed.stdout

    from jcheng_perception_core.cell_frame import (
        load_cell_frame, view_bias_for)
    import yaml
    payload = yaml.safe_load(text)
    seed = payload['samples'][0]['seed_m']
    assert abs(seed[0] - POSE[0]) < 0.01
    assert abs(seed[1] - POSE[1]) < 0.01
    bias = view_bias_for(
        load_cell_frame(REPO_ROOT / 'config' / 'cell_piper_x.yaml'),
        'camera_color_optical_frame')
    assert bias is not None and bias.offset_m[0] == pytest.approx(0.027)
    # a frame outside the repo keeps its absolute path; inside it becomes
    # repo-relative (checked by the writer, not by this test)


def test_collect_appends_and_refuses_a_duplicate(tmp_path):
    manifest = tmp_path / 'samples.yaml'
    assert _collect(tmp_path, manifest, 'p1').returncode == 0
    assert _collect(tmp_path, manifest, 'p2').returncode == 0
    text = manifest.read_text(encoding='utf-8')
    assert text.count('truth_source:') == 2

    duplicate = _collect(tmp_path, manifest, 'p1')
    assert duplicate.returncode == 2
    assert 'already exists' in duplicate.stderr
    assert manifest.read_text(encoding='utf-8').count('truth_source:') == 2

    replaced = _collect(tmp_path, manifest, 'p1', '--replace', '--note', 'redo')
    assert replaced.returncode == 0, replaced.stderr
    assert 'note: redo' in manifest.read_text(encoding='utf-8')
    assert manifest.read_text(encoding='utf-8').count('truth_source:') == 2


def test_collect_print_only_does_not_write(tmp_path):
    manifest = tmp_path / 'samples.yaml'
    completed = _collect(tmp_path, manifest, 'p1', '--print-only')
    assert completed.returncode == 0, completed.stderr
    assert not manifest.exists()
    assert 'id: p1' in completed.stdout


def test_collect_requires_a_valid_truth_source(tmp_path):
    frame = _frame(tmp_path)
    completed = _run(
        '--samples', str(tmp_path / 's.yaml'), '--id', 'x',
        '--image', str(frame), '--truth', '0.25', '0.12',
        '--truth-source', 'guess')
    assert completed.returncode == 2
    assert 'truth-source' in completed.stderr


def test_collect_scans_a_grid_around_a_rough_seed(tmp_path):
    """A 5 mm seed error must still collect with --grid-mm (scan_seeds)."""
    manifest = tmp_path / 'samples.yaml'
    frame = _frame(tmp_path)
    completed = _run(
        '--samples', str(manifest), '--id', 'p1', '--image', str(frame),
        '--seed', '0.245', '0.115', '--grid-mm', '8', '--grid-step-mm', '2',
        '--truth', '0.25', '0.12', '--truth-source', 'touch_point')
    assert completed.returncode == 0, completed.stderr
    assert 'wrote 1 sample' in completed.stdout


def test_collect_warns_on_a_truth_far_from_the_detection(tmp_path):
    manifest = tmp_path / 'samples.yaml'
    frame = _frame(tmp_path)
    completed = _run(
        '--samples', str(manifest), '--id', 'p1', '--image', str(frame),
        '--seed', '0.25', '0.12', '--truth', '0.40', '0.12',
        '--truth-source', 'ruler')
    assert completed.returncode == 0, completed.stderr
    assert 'larger than any registered correction' in completed.stderr
