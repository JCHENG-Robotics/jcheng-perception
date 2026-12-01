"""Depth target node tests: the ROS-free source, payload and guards.

The rclpy node and the Orbbec SDK are not opened; the tests exercise the
measurement wrapper and the JSON payload that the node publishes.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from helpers import REPO_ROOT
from test_depth_target import CAMERA, CELL_FROM_CAMERA, ROI, SCALE, render

SPEC = importlib.util.spec_from_file_location(
    'depth_target_node',
    REPO_ROOT / 'scripts' / 'depth_target_node.py')
node = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(node)


def test_source_measures_a_rendered_frame():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    source = node.DepthTargetSource(
        CAMERA, CELL_FROM_CAMERA, scale=SCALE,
        scale_source='test', roi=ROI, options={})
    result = source.measure(raw)
    assert np.linalg.norm(result.center_m[:2] - (0.25, 0.10)) < 0.002
    assert result.yaw_source == 'side_wall'


def test_payload_has_the_cli_shape_and_capture_stamp():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    source = node.DepthTargetSource(
        CAMERA, CELL_FROM_CAMERA, scale=SCALE,
        scale_source='test', roi=ROI, options={})
    result = source.measure(raw)
    stamp = '2026-12-01T08:12:48.707213+00:00'
    payload = node.build_payload(
        result, scale=SCALE, scale_source='test',
        source={'node': 'test', 'serial': 'TEST'}, stamp=stamp)
    assert payload['frame_id'] == 'depth_top_rectangle'
    assert payload['stamp'] == stamp
    assert payload['yaw_source'] == 'side_wall'
    assert payload['dimensions_m'] == pytest.approx(
        [result.length_m, result.width_m])
    assert payload['source'] == {'node': 'test', 'serial': 'TEST'}
    assert len(payload['transform']) == 4
    assert 'table' in payload
    assert 'top_plane' in payload
    json.dumps(payload)


def test_rate_guard():
    assert node._rate_hz('1') == 1.0
    assert node._rate_hz('5') == 5.0
    for value in ('0.4', '5.1', '0'):
        with pytest.raises(argparse.ArgumentTypeError):
            node._rate_hz(value)


def test_domain_guard_only_allows_the_capability_domain():
    assert node._domain_ok(42)
    for value in (0, 41, 43, 77):
        assert not node._domain_ok(value)
