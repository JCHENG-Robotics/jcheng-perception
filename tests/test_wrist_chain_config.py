"""Calibrated wrist-chain config guards (pairing and values)."""

import math

import numpy as np
import pytest
import yaml

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import load_cell_frame

CONFIG = REPO_ROOT / 'config' / 'wrist_kinematics_piper_x.yaml'
CELL = REPO_ROOT / 'config' / 'cell_piper_x.yaml'


def test_wrist_chain_schema_and_lengths():
    payload = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    assert payload['schema'] == 'jcheng.system.arm_kinematics.v1'
    assert payload['chain'] == 'arm'
    assert len(payload['links']) == 6
    assert payload['joints'] == ['joint1', 'joint2', 'joint3', 'joint4',
                                 'joint5', 'joint6']
    # The 2026-12-03 j4-extension fit (16 poses) lengths: base z, a2, a3,
    # a4, d5.
    assert payload['links'][0]['xyz'][2] == pytest.approx(0.123124, abs=1e-6)
    assert payload['links'][2]['xyz'][0] == pytest.approx(0.247760, abs=1e-6)
    assert payload['links'][3]['xyz'][0] == pytest.approx(0.234694, abs=1e-6)
    assert payload['links'][4]['xyz'][0] == pytest.approx(0.067693, abs=1e-6)
    assert payload['links'][5]['xyz'][1] == pytest.approx(-0.031784, abs=1e-6)


def test_cell_wrist_matrix_and_id_stay_paired_with_the_chain():
    registry = load_cell_frame(str(CELL))
    tool = next(item for item in registry.tools
                if item.name == 'wrist_camera_left')
    assert tool.calibration_id == 'calib_flange_left_wrist_20261203_j4band'
    assert tool.matrix[0][3] == pytest.approx(-0.011564, abs=1e-6)
    assert tool.matrix[1][3] == pytest.approx(-0.055561, abs=1e-6)
    assert tool.matrix[2][3] == pytest.approx(0.034457, abs=1e-6)
    # The matrix must be a rigid transform.
    rotation = tool.matrix[:3, :3]
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5)
    assert np.linalg.det(rotation) == pytest.approx(1.0, abs=1e-5)
