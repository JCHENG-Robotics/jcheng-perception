"""Cell/world frame registry validation and composition tests."""

import subprocess
import sys

import numpy as np
import pytest
import yaml

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import (
    SCHEMA,
    CellFrameError,
    load_cell_frame,
    missing_evidence,
    parse_cell_frame,
    summarize,
    transform_between,
    transform_root_to,
)

EXAMPLE = REPO_ROOT / 'config' / 'cell_piper_x.example.yaml'


def _edge(parent, child, matrix, **overrides):
    """Return a valid measured edge, with optional field overrides."""
    entry = {
        'parent': parent,
        'child': child,
        'matrix': np.asarray(matrix).tolist(),
        'method': 'touch_points',
        'calibration_id': 'calib_{}_{}'.format(parent, child),
        'date': '2026-11-29',
        'evidence': 'evidence/calibration_20261129_cell_frame/README.md',
        'verification': 'Partially verified',
        'residual': {
            'translation_rms_mm': 1.0,
            'rotation_rms_deg': 0.1,
            'held_out_max_mm': 2.0,
            'samples': 6,
        },
    }
    entry.update(overrides)
    return entry


def _document(transforms, basis='measured', tools=None):
    """Return a minimal cell frame document."""
    document = {
        'schema': SCHEMA,
        'cell': {
            'id': 'cell_test',
            'root_frame': 'cell',
            'base_frame': 'base_link',
            'basis': basis,
        },
        'transforms': transforms,
    }
    if tools is not None:
        document['tools'] = tools
    return document


def _tool(name='tcp_left', parent='flange_link', matrix=None, **overrides):
    """Return a valid measured tool offset, with optional overrides."""
    entry = {
        'name': name,
        'parent': parent,
        'child': 'tcp_left',
        'matrix': np.asarray(
            np.eye(4) if matrix is None else matrix).tolist(),
        'method': 'caliper',
        'calibration_id': 'calib_{}'.format(name),
        'date': '2026-11-29',
        'evidence': 'evidence/calibration_20261129_cell_frame/README.md',
        'verification': 'Unverified',
    }
    entry.update(overrides)
    return entry


def _write(tmp_path, document, name='cell.yaml'):
    """Write a document and return its path as a string."""
    path = tmp_path / name
    path.write_text(yaml.safe_dump(document), encoding='utf-8')
    return str(path)


def _turn_about_z():
    """Return a 90 deg rotation about +Z with a 0.1 m z offset."""
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ]
    matrix[:3, 3] = [0.0, 0.0, 0.1]
    return matrix


def test_example_template_is_incomplete():
    cell = load_cell_frame(str(EXAMPLE))
    assert cell.root_frame == 'cell'
    assert cell.base_frame == 'base_link'
    assert cell.basis == 'unmeasured'
    assert cell.edges == []
    assert cell.complete is False
    summary = summarize(cell)
    assert summary['edge_count'] == 0
    assert summary['complete'] is False


def test_valid_chain_composes():
    base = np.eye(4)
    base[:3, 3] = [1.0, 2.0, 0.5]
    turn = _turn_about_z()
    document = _document([
        _edge('cell', 'base_link', base),
        _edge('base_link', 'tcp_left', turn),
    ])
    cell = parse_cell_frame(document)
    assert cell.complete is True
    assert np.allclose(transform_root_to(cell, 'base_link'), base)
    composed = transform_between(cell, 'cell', 'tcp_left')
    assert np.allclose(composed, base @ turn, atol=1e-12)
    back = transform_between(cell, 'tcp_left', 'base_link')
    assert np.allclose(back @ turn, np.eye(4), atol=1e-12)
    assert np.allclose(
        transform_between(cell, 'cell', 'cell'), np.eye(4), atol=1e-12)


def test_unknown_frame_cannot_be_composed():
    base = np.eye(4)
    cell = parse_cell_frame(_document([_edge('cell', 'base_link', base)]))
    with pytest.raises(CellFrameError, match='not connected'):
        transform_between(cell, 'cell', 'ghost')


def test_non_orthonormal_rotation_rejected():
    matrix = np.eye(4)
    matrix[0, 0] = 2.0
    with pytest.raises(CellFrameError, match='orthonormal'):
        parse_cell_frame(_document([_edge('cell', 'base_link', matrix)]))


def test_reflection_rejected():
    matrix = np.eye(4)
    matrix[0, 0] = -1.0
    with pytest.raises(CellFrameError, match='determinant'):
        parse_cell_frame(_document([_edge('cell', 'base_link', matrix)]))


def test_duplicate_child_rejected():
    base = np.eye(4)
    document = _document([
        _edge('cell', 'base_link', base),
        _edge('cell', 'base_link', base),
    ])
    with pytest.raises(CellFrameError, match='duplicate child'):
        parse_cell_frame(document)


def test_unknown_parent_rejected():
    with pytest.raises(CellFrameError, match='parent'):
        parse_cell_frame(_document([_edge('moon', 'base_link', np.eye(4))]))


def test_cycle_rejected():
    identity = np.eye(4)
    document = _document([
        _edge('cell', 'c', identity),
        _edge('a', 'b', identity),
        _edge('b', 'a', identity),
    ])
    with pytest.raises(CellFrameError, match='cycle'):
        parse_cell_frame(document)


def test_verified_requires_residual_and_samples():
    document = _document([
        _edge('cell', 'base_link', np.eye(4), verification='Verified',
              residual=None),
    ])
    with pytest.raises(CellFrameError, match='requires a residual'):
        parse_cell_frame(document)
    document = _document([
        _edge('cell', 'base_link', np.eye(4), verification='Verified',
              residual={
                  'translation_rms_mm': 1.0,
                  'rotation_rms_deg': 0.1,
                  'held_out_max_mm': 2.0,
                  'samples': 0,
              }),
    ])
    with pytest.raises(CellFrameError, match='at least one sample'):
        parse_cell_frame(document)


def test_basis_and_transforms_must_agree():
    with pytest.raises(
            CellFrameError, match='requires at least one transform'):
        parse_cell_frame(_document([], basis='measured'))
    with pytest.raises(CellFrameError, match='must be "measured"'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))], basis='unmeasured'))


def test_bad_date_rejected():
    with pytest.raises(CellFrameError, match='ISO 8601'):
        parse_cell_frame(_document([
            _edge('cell', 'base_link', np.eye(4), date='2026-13-01'),
        ]))


def test_evidence_must_be_repository_relative():
    with pytest.raises(CellFrameError, match='repository-relative'):
        parse_cell_frame(_document([
            _edge('cell', 'base_link', np.eye(4),
                  evidence='/tmp/calibration.json'),
        ]))
    with pytest.raises(CellFrameError, match='\\.\\.'):
        parse_cell_frame(_document([
            _edge('cell', 'base_link', np.eye(4),
                  evidence='../outside.json'),
        ]))


def test_missing_evidence_is_reported(tmp_path):
    cell = parse_cell_frame(_document([
        _edge('cell', 'base_link', np.eye(4),
              evidence='evidence/does_not_exist/README.md'),
    ]))
    missing = missing_evidence(cell, str(tmp_path))
    assert len(missing) == 1
    assert 'cell -> base_link' in missing[0]


def test_negative_residual_rejected():
    with pytest.raises(CellFrameError, match='non-negative'):
        parse_cell_frame(_document([
            _edge('cell', 'base_link', np.eye(4), residual={
                'translation_rms_mm': -1.0,
                'rotation_rms_deg': 0.1,
                'held_out_max_mm': 2.0,
                'samples': 6,
            }),
        ]))


def test_summary_counts_verification_states():
    cell = parse_cell_frame(_document([
        _edge('cell', 'base_link', np.eye(4)),
        _edge('base_link', 'top_optical', np.eye(4),
              verification='Unverified', residual=None),
    ]))
    summary = summarize(cell)
    assert summary['edge_count'] == 2
    assert summary['verification'] == {
        'Partially verified': 1,
        'Unverified': 1,
    }
    assert summary['frames'] == [
        'base_link', 'cell', 'top_optical']


def test_cli_validates_example_and_fixture(tmp_path):
    script = REPO_ROOT / 'scripts' / 'cell_frame.py'
    good = subprocess.run(
        [sys.executable, str(script), 'validate'],
        capture_output=True, text=True, check=False)
    assert good.returncode == 0, good.stderr
    assert 'cell_piper_x_20261129' in good.stdout

    bad_path = tmp_path / 'bad.yaml'
    bad_path.write_text('schema: wrong\n', encoding='utf-8')
    bad = subprocess.run(
        [sys.executable, str(script), '--config', str(bad_path), 'validate'],
        capture_output=True, text=True, check=False)
    assert bad.returncode == 1
    assert 'invalid' in bad.stderr


def test_tool_offset_is_not_in_the_cell_tree():
    cell = parse_cell_frame(_document(
        [_edge('cell', 'base_link', np.eye(4))],
        tools=[_tool(matrix=np.eye(4))]))
    assert len(cell.tools) == 1
    assert cell.tools[0].name == 'tcp_left'
    assert cell.tools[0].parent == 'flange_link'
    with pytest.raises(CellFrameError, match='not connected'):
        transform_between(cell, 'cell', 'tcp_left')
    summary = summarize(cell)
    assert summary['tool_count'] == 1
    assert summary['tools'] == ['tcp_left']
    assert summary['methods'] == ['caliper', 'touch_points']


def test_hand_eye_tool_with_residual_is_accepted():
    """An eye-in-hand camera is a tool offset on flange_link, not a cell edge."""
    cell = parse_cell_frame(_document(
        [_edge('cell', 'base_link', np.eye(4))],
        tools=[_tool(
            name='wrist_camera_left',
            child='wrist_camera_color_optical_frame',
            method='hand_eye',
            verification='Partially verified',
            residual={
                'translation_rms_mm': 1.28,
                'rotation_rms_deg': 0.54,
                'held_out_max_mm': 3.12,
                'samples': 225,
            },
        )]))
    assert cell.tools[0].method == 'hand_eye'
    assert cell.tools[0].residual.samples == 225
    assert 'hand_eye' in summarize(cell)['methods']
    with pytest.raises(CellFrameError, match='not connected'):
        transform_between(cell, 'cell', 'wrist_camera_color_optical_frame')


def test_duplicate_tool_name_rejected():
    with pytest.raises(CellFrameError, match='duplicate tool name'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))],
            tools=[_tool(), _tool()]))


def test_tool_requires_measured_basis():
    with pytest.raises(CellFrameError, match='must be "measured"'):
        parse_cell_frame(_document(
            [], basis='unmeasured', tools=[_tool()]))


def test_tool_verified_requires_residual():
    with pytest.raises(CellFrameError, match='requires a residual'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))],
            tools=[_tool(verification='Verified')]))


def test_missing_evidence_includes_tools(tmp_path):
    cell = parse_cell_frame(_document(
        [_edge('cell', 'base_link', np.eye(4))],
        tools=[_tool(evidence='evidence/does_not_exist/README.md')]))
    missing = missing_evidence(cell, str(tmp_path))
    assert any('tool tcp_left' in item for item in missing)


_JAW = {
    'closing_axis': 'tool +x',
    'command_to_mm': 1000.0,
    'gap_samples_mm': [
        {'command': 0.075, 'feedback_mm': 74.7},
        {'command': 0.0995, 'feedback_mm': 99.2},
    ],
    'tilt_deg': None,
}


def test_jaw_mapping_is_parsed_and_optional():
    """A tool may carry the jaw opening mapping; it is not a transform."""
    without = parse_cell_frame(_document(
        [_edge('cell', 'base_link', np.eye(4))], tools=[_tool()]))
    assert without.tools[0].jaw is None

    cell = parse_cell_frame(_document(
        [_edge('cell', 'base_link', np.eye(4))], tools=[_tool(jaw=_JAW)]))
    jaw = cell.tools[0].jaw
    assert jaw.closing_axis == 'tool +x'
    assert jaw.gap_mm(0.0995) == pytest.approx(99.5)
    assert jaw.gap_samples_mm == ((0.075, 74.7), (0.0995, 99.2))
    assert jaw.tilt_deg is None


def test_jaw_mapping_rejects_a_sample_off_the_model():
    """A sample that disagrees with the command factor fails closed."""
    bad = dict(_JAW, gap_samples_mm=[
        {'command': 0.0995, 'feedback_mm': 126.53}])
    with pytest.raises(CellFrameError, match='models 99.5 mm, measured 126.5'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))], tools=[_tool(jaw=bad)]))


def test_jaw_mapping_rejects_a_non_positive_factor():
    bad = dict(_JAW, command_to_mm=0.0, gap_samples_mm=[])
    with pytest.raises(CellFrameError, match='must be positive'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))], tools=[_tool(jaw=bad)]))


def test_jaw_mapping_requires_the_closing_axis():
    bad = {key: value for key, value in _JAW.items() if key != 'closing_axis'}
    with pytest.raises(CellFrameError, match='jaw.closing_axis'):
        parse_cell_frame(_document(
            [_edge('cell', 'base_link', np.eye(4))], tools=[_tool(jaw=bad)]))
