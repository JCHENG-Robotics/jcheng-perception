"""Two-view metric tests: pairing, pose grouping and the P3 gate."""

import json
import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import eval_two_view  # noqa: E402


def record(index, x_top, x_wrist, joints, wrist_ok=True,
           top_ok=True, yaw_top=0.0, yaw_wrist=0.0):
    return {
        'stamp_ns': index * 100_000_000,
        'frame_index': index,
        'joints_rad': joints,
        'top': {'ok': top_ok, 'position_m': [x_top, 0.12, 0.017],
                'yaw_deg': yaw_top, 'depth_m': 0.5,
                'error': '' if top_ok else 'no bluish-white tray'},
        'wrist': {'ok': wrist_ok, 'position_m': [x_wrist, 0.12, 0.017],
                  'yaw_deg': yaw_wrist, 'depth_m': 0.3,
                  'error': '' if wrist_ok else 'wrist footprint 115 x 38 mm '
                                               'is outside the window'},
    }


def test_pair_record_uses_wrist_minus_top():
    pair = eval_two_view.pair_record(record(0, 0.200, 0.205, [0.0] * 6))
    assert pair['dx_mm'] == pytest.approx(5.0)
    assert pair['dy_mm'] == pytest.approx(0.0)
    assert pair['distance_mm'] == pytest.approx(5.0)


def test_yaw_error_is_modulo_pi():
    assert eval_two_view.yaw_error_deg(0.0, 179.0) < 2.0
    assert eval_two_view.yaw_error_deg(0.0, 90.0) == pytest.approx(90.0)


def test_pose_groups_split_on_a_joint_change():
    pairs = [
        eval_two_view.pair_record(record(0, 0.2, 0.205, [0.0] * 6)),
        eval_two_view.pair_record(record(1, 0.2, 0.205, [0.01] * 6)),
        eval_two_view.pair_record(record(2, 0.3, 0.32,
                                         [0.0, math.radians(90), 0, 0, 0, 0])),
        eval_two_view.pair_record(record(3, 0.3, 0.32,
                                         [0.0, math.radians(91), 0, 0, 0, 0])),
    ]
    groups = eval_two_view.pose_groups(pairs)
    assert len(groups) == 2
    assert [len(group) for group in groups] == [2, 2]


def test_summarize_reports_per_pose_and_rejections(tmp_path):
    lines = [
        record(0, 0.200, 0.205, [0.0] * 6),
        record(1, 0.200, 0.205, [0.0] * 6),
        record(2, 0.200, 0.205, [0.0] * 6),
        record(3, 0.300, 0.320, [0.0, math.radians(90), 0, 0, 0, 0]),
        record(4, 0.300, 0.320, [0.0, math.radians(90), 0, 0, 0, 0]),
        record(5, 0.300, 0.320, [0.0, math.radians(90), 0, 0, 0, 0]),
        record(6, 0.300, 0.320, [0.0, math.radians(90), 0, 0, 0, 0],
               wrist_ok=False),
    ]
    log = tmp_path / 'views.jsonl'
    log.write_text('\n'.join(json.dumps(line) for line in lines) + '\n',
                   encoding='utf-8')
    metrics, pairs = eval_two_view.summarize(str(log))
    assert metrics['records'] == 7
    assert metrics['both_ok'] == 6
    assert metrics['wrist_only'] == 0
    assert metrics['distance_mm']['median'] == pytest.approx(12.5)
    assert metrics['poses'] == 2
    assert metrics['per_pose'][0]['within_p3_15mm'] is True
    assert metrics['per_pose'][1]['within_p3_15mm'] is False
    assert metrics['per_pose'][1]['median_dx_mm'] == pytest.approx(20.0)
    assert any('wrist' in reason
               for reason in metrics['wrist_rejections'])


def test_report_renders_without_real_data(tmp_path):
    metrics = {
        'log': 'views.jsonl', 'records': 3, 'both_ok': 2, 'top_only': 1,
        'wrist_only': 0, 'neither': 0,
        'distance_mm': {'n': 2, 'median': 1.0, 'p95': 2.0, 'max': 2.0},
        'yaw_error_deg': {'n': 2, 'median': 0.5, 'p95': 1.0, 'max': 1.0},
        'dx_mm': {'n': 2, 'median': 0.5, 'p95': 1.0, 'max': 1.0},
        'dy_mm': {'n': 2, 'median': 0.0, 'p95': 0.0, 'max': 0.0},
        'gate': {'distance_mm': 30.0, 'yaw_deg': 15.0, 'fraction': 1.0},
        'p3_mm': 15.0, 'poses': 1,
        'per_pose': [{
            'index': 0, 'frames': 2,
            'distance_mm': {'n': 2, 'median': 1.0, 'p95': 2.0, 'max': 2.0},
            'yaw_error_deg': {'n': 2, 'median': 0.5, 'p95': 1.0, 'max': 1.0},
            'median_dx_mm': 0.5, 'median_dy_mm': 0.0,
            'within_p3_15mm': True, 'within_gate': 1.0,
        }],
        'top_rejections': {}, 'wrist_rejections': {},
    }
    path = tmp_path / 'report.md'
    eval_two_view.write_report(str(path), metrics)
    text = path.read_text(encoding='utf-8')
    assert 'Two-view agreement' in text
    assert 'per pose' in text.lower()
    assert '| 0 | 2 |' in text
