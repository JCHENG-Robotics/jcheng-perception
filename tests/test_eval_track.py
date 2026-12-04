"""Eval-bench tests: source plumbing and failure isolation (no models)."""

import argparse
import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.track_eval import PoseLabel, score_prediction

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import eval_track  # noqa: E402

K = np.array([
    [366.482, 0.0, 322.811],
    [0.0, 369.152, 249.110],
    [0.0, 0.0, 1.0],
])
D = np.array([-0.0527, 0.3484, -0.0005, 0.0006, -1.1435]).reshape(1, -1)
CELL_FROM_CAMERA = np.array([
    [1.0, 0.0, 0.0, 0.150],
    [0.0, -1.0, 0.0, 0.000],
    [0.0, 0.0, -1.0, 0.550],
    [0.0, 0.0, 0.0, 1.0],
])
CENTRE = np.array([0.240, 0.120, 0.017])
YAW = math.radians(-6.0)


def scene():
    import cv2

    image = np.zeros((480, 640, 3), np.uint8)
    image[:, :] = (140, 175, 200)  # tan table in BGR
    pixels = eval_track.undistorted_corners(
        CENTRE, YAW, 0.128, 0.086, 0.017, K, CELL_FROM_CAMERA)
    cv2.fillPoly(image, [pixels.astype(np.int32)], (240, 240, 225))
    return image, pixels


def label(pixels):
    return PoseLabel(
        name='frame_0001', split='val', center_m=CENTRE, yaw_rad=YAW,
        corners_px=pixels, length_m=0.128, width_m=0.086, height_m=0.017,
        source='synthetic', visible=(True, True, True, True), quality={})


def test_colour_fit_recovers_a_synthetic_pose():
    image, pixels = scene()
    corners, centre, yaw, elapsed_ms = eval_track.run_source(
        'colour-fit', image, label(pixels), K, CELL_FROM_CAMERA,
        {'distortion': D})
    score = score_prediction(label(pixels), corners, centre, yaw)
    assert score['corner_mean_px'] < 2.0
    assert score['center_mm'] < 3.0
    assert score['yaw_deg'] < 1.0
    assert elapsed_ms >= 0.0


def test_production_fails_closed_on_a_blank_frame():
    image = np.full((480, 640, 3), 90, np.uint8)
    pixels = eval_track.undistorted_corners(
        CENTRE, YAW, 0.128, 0.086, 0.017, K, CELL_FROM_CAMERA)
    with pytest.raises(eval_track.ServoObservationError):
        eval_track.run_source(
            'production', image, label(pixels), K, CELL_FROM_CAMERA,
            {'distortion': D})


def test_source_summary_counts_failures():
    records = [
        {'ok': True, 'time_ms': 5.0,
         'score': {'corner_mean_px': 1.0, 'center_mm': 2.0, 'yaw_deg': 0.1}},
        {'ok': False, 'reason': 'no bluish-white tray in the frame',
         'time_ms': 0.0},
    ]
    summary = eval_track.source_summary(records)
    assert summary['frames'] == 2
    assert summary['ok'] == 1
    assert summary['failed'] == 1
    assert summary['failure_reasons'] == {
        'no bluish-white tray in the frame': 1}
    assert summary['score']['frames'] == 1


def test_report_and_metrics_stay_path_free(tmp_path):
    labels = [label(scene()[1])]
    args = argparse.Namespace(
        sources=['production'], labels='/secret/place/labels.jsonl')
    summaries = {'production': eval_track.source_summary([])}
    split_summaries = {'val': {'production': eval_track.source_summary([])}}
    label_info = {'name': 'labels.jsonl', 'sha256': 'deadbeef'}
    report = tmp_path / 'report.md'
    eval_track.write_report(
        str(report), summaries, split_summaries, labels, label_info, args,
        {'opencv': '4.9.0', 'config': 'cell_piper_x.yaml'})
    text = report.read_text(encoding='utf-8')
    assert '/secret/place' not in text
    assert 'labels.jsonl' in text
    assert 'deadbeef' in text


def test_format_value_handles_missing_metrics():
    assert eval_track.format_value({'score': {'frames': 0}},
                                   'corner_median_px', 'median') == '-'
    assert eval_track.format_value(
        {'time_ms': {'median': 1.234}}, 'time_ms', 'median') == '1.23'
