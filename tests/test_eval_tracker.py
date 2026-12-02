"""Tracker-evaluation tests: sequence stamps, coasting, horizon prediction."""

import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.track_eval import PoseLabel

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import eval_tracker  # noqa: E402

CORNERS = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [0.0, 5.0]])


def make_label(name, x=0.24, y=0.12, yaw=0.1):
    return PoseLabel(
        name=name, split='train', center_m=np.array([x, y, 0.017]),
        yaw_rad=yaw, corners_px=CORNERS, length_m=0.128, width_m=0.086,
        height_m=0.017, source='synthetic', visible=(True,) * 4, quality={})


def test_sweep_sequence_uses_frame_index_times_250ms():
    labels = [make_label('frame_0004'), make_label('20261201_tray_prior'),
              make_label('frame_0000'), make_label('frame_0002')]
    sequence = eval_tracker.sweep_sequence(labels)
    assert [stamp for stamp, _ in sequence] == [
        0, int(0.5e9), int(1.0e9)]


def test_tracker_pass_bridges_a_missing_frame():
    labels = [make_label('frame_{:04d}'.format(index),
                         x=0.20 + 0.001 * index)
              for index in range(8)]
    measurements = []
    for index in range(8):
        stamp = int(index * eval_tracker.SWEEP_PERIOD_S * 1e9)
        ok = index != 4
        measurements.append(
            (stamp, ok, (np.array([labels[index].center_m[0],
                                   labels[index].center_m[1]]),
                         labels[index].yaw_rad) if ok else None,
             None if ok else 'synthetic failure'))
    records, metrics = eval_tracker.tracker_pass(
        measurements, labels, {'coast_s': 0.30, 'lost_s': 0.80})
    modes = [record['mode'] for record in records]
    assert modes[4] == 'coasted'
    assert metrics['measured']['frames'] == 7
    assert metrics['coasted']['frames'] == 1
    assert metrics['valid_frames'] == 8
    assert metrics['coasted']['tracker_mm']['median'] < 2.0


def test_tracker_pass_marks_lost_after_the_window():
    labels = [make_label('frame_{:04d}'.format(index))
              for index in range(6)]
    measurements = [(int(index * 0.25e9), index == 0,
                     (np.array([0.24, 0.12]), 0.1) if index == 0 else None,
                     None if index == 0 else 'gap')
                    for index in range(6)]
    records, metrics = eval_tracker.tracker_pass(
        measurements, labels, {'coast_s': 0.30, 'lost_s': 0.80})
    assert records[0]['mode'] == 'measured'
    assert records[2]['mode'] == 'coasted'
    assert records[4]['mode'] == 'lost'
    assert metrics['lost']['frames'] == 2


def test_horizon_prediction_beats_zero_order_hold():
    labels = []
    measurements = []
    for index in range(10):
        position = np.array([0.20 + 0.01 * index, 0.12 - 0.005 * index])
        labels.append(make_label(
            'frame_{:04d}'.format(index), x=position[0], y=position[1],
            yaw=0.1))
        measurements.append((
            int(index * eval_tracker.SWEEP_PERIOD_S * 1e9), True,
            (position, 0.1), None))
    horizon = eval_tracker.horizon_pass(
        measurements, labels, {'coast_s': 0.30, 'lost_s': 0.80})
    assert '0.25s' in horizon
    block = horizon['0.25s']
    assert block['samples'] > 0
    assert block['tracker_mm']['median'] < 0.5 * block['zoh_mm']['median']
