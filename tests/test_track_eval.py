"""Track-evaluation tests: label geometry, symmetry scoring, aggregation."""

import math

import numpy as np
import pytest

from jcheng_perception_core.track_eval import (
    PoseLabel,
    crop_side_for,
    crop_window,
    map_from_crop,
    map_to_crop,
    TrackEvalError,
    aggregate_scores,
    best_symmetry_corners,
    corner_error_px,
    pose_error,
    score_prediction,
    summarize,
    undistorted_corners,
    wrap_pi,
    yaw_error_rad,
)

K = np.array([
    [400.0, 0.0, 320.0],
    [0.0, 400.0, 240.0],
    [0.0, 0.0, 1.0],
])
# Camera 0.55 m above the cell, looking straight down. The optical frame keeps
# a right-handed basis: x right, y down (= -cell y), z forward (= -cell z).
CELL_FROM_CAMERA = np.array([
    [1.0, 0.0, 0.0, 0.15],
    [0.0, -1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0, 0.55],
    [0.0, 0.0, 0.0, 1.0],
])
HEIGHT = 0.017


def label(corners, visible=(True, True, True, True), name='frame_0001'):
    return PoseLabel(
        name=name,
        split='val',
        center_m=np.array([0.24, 0.12, HEIGHT]),
        yaw_rad=math.radians(-6.0),
        corners_px=np.asarray(corners, dtype=np.float64),
        length_m=0.128,
        width_m=0.086,
        height_m=HEIGHT,
        source='known_rectangle_search',
        visible=visible,
        quality={'edge_rms_mm': 0.7},
    )


def corners(yaw_deg=-6.0):
    return undistorted_corners(
        [0.24, 0.12, HEIGHT], math.radians(yaw_deg), 0.128, 0.086, HEIGHT,
        K, CELL_FROM_CAMERA)


def test_undistorted_corners_are_a_visible_rectangle():
    pixels = corners()
    assert pixels.shape == (4, 2)
    assert np.all(np.isfinite(pixels))
    # 128 x 86 mm at 0.53 m with fx 400 projects to roughly 96 x 65 px.
    lengths = [np.linalg.norm(pixels[(index + 1) % 4] - pixels[index])
               for index in range(4)]
    assert lengths[0] == pytest.approx(lengths[2], rel=0.02)
    assert lengths[1] == pytest.approx(lengths[3], rel=0.02)
    assert max(lengths) > min(lengths) * 1.3


def test_corner_error_is_zero_for_the_same_label():
    pixels = corners()
    per_corner, mean_px, assignment = corner_error_px(pixels, pixels)
    assert mean_px == pytest.approx(0.0, abs=1e-9)
    assert (per_corner < 1e-9).all()
    assert assignment == (1, 0)


def test_corner_error_ignores_a_half_turn():
    pixels = corners()
    turned = np.roll(pixels[::-1], 0, axis=0)
    per_corner, mean_px, _ = corner_error_px(turned, pixels)
    assert mean_px == pytest.approx(0.0, abs=1e-9)
    assert (per_corner < 1e-9).all()


def test_corner_error_ignores_hidden_corners():
    pixels = corners()
    broken = pixels.copy()
    broken[0] += 80.0
    per_corner, mean_px, _ = corner_error_px(
        broken, pixels, visible=(False, True, True, True))
    assert mean_px == pytest.approx(0.0, abs=1e-9)
    _, visible_mean, _ = corner_error_px(
        broken, pixels, visible=(True, True, True, True))
    # The corner moved by (80, 80) px; one corner of four.
    assert visible_mean == pytest.approx(80.0 * math.sqrt(2.0) / 4.0, abs=1e-6)


def test_corner_error_rejects_empty_visibility():
    with pytest.raises(TrackEvalError):
        corner_error_px(corners(), corners(), visible=(False,) * 4)


def test_yaw_errors_are_modulo_pi():
    assert abs(abs(wrap_pi(3.0 * math.pi)) - math.pi) < 1e-9
    assert yaw_error_rad(0.0, math.pi) == pytest.approx(0.0, abs=1e-9)
    assert math.degrees(yaw_error_rad(0.0, math.pi)) == pytest.approx(0.0)
    assert math.degrees(yaw_error_rad(0.0, math.pi / 2.0)) == pytest.approx(90.0)


def test_pose_error_is_planar_millimetres_and_yaw():
    planar_mm, yaw_deg = pose_error(
        [0.240, 0.120, HEIGHT], 0.0, [0.243, 0.124, 0.0], 0.0)
    assert planar_mm == pytest.approx(5.0, abs=1e-6)
    assert yaw_deg == pytest.approx(0.0, abs=1e-9)


def test_score_prediction_reports_the_pose_and_ignores_hidden_corner():
    pixels = corners()
    hidden = label(pixels, visible=(False, True, True, True))
    broken = pixels.copy()
    broken[0] += 50.0
    score = score_prediction(
        hidden, broken, center_m=[0.240, 0.120, HEIGHT], yaw_rad=0.0)
    assert score['corner_mean_px'] == pytest.approx(0.0, abs=1e-9)
    assert score['center_mm'] == pytest.approx(0.0, abs=1e-6)
    assert score['yaw_deg'] == pytest.approx(math.degrees(
        yaw_error_rad(0.0, math.radians(-6.0))), abs=1e-6)
    assert score['n_visible'] == 3


def test_summarize_and_aggregate():
    values = [1.0, 2.0, 3.0, 4.0]
    summary = summarize(values)
    assert summary['n'] == 4
    assert summary['median'] == pytest.approx(2.5)
    assert summary['p95'] == pytest.approx(3.85)
    assert summarize([])['n'] == 0
    scores = [{'corner_mean_px': 1.0, 'center_mm': 2.0, 'yaw_deg': 0.1},
              {'corner_mean_px': 3.0, 'center_mm': 4.0, 'yaw_deg': 0.3}]
    aggregate = aggregate_scores(scores)
    assert aggregate['frames'] == 2
    assert aggregate['corner_mean_px']['max'] == pytest.approx(3.0)
    assert aggregate['center_mm']['median'] == pytest.approx(3.0)


def test_label_round_trip():
    pixels = corners()
    original = label(pixels)
    restored = PoseLabel.from_dict(original.as_dict())
    assert restored.name == original.name
    assert restored.visible == original.visible
    assert restored.yaw_rad == pytest.approx(original.yaw_rad)
    assert np.allclose(restored.corners_px, original.corners_px)


def test_best_symmetry_corners_restores_order():
    pixels = corners()
    shuffled = np.roll(pixels, 2, axis=0)
    restored = best_symmetry_corners(shuffled, pixels)
    assert np.allclose(restored, pixels)


def test_label_rejects_bad_shapes():
    payload = label(corners()).as_dict()
    payload['corners_px'] = [[0.0, 0.0]] * 3
    with pytest.raises(TrackEvalError):
        PoseLabel.from_dict(payload)


def test_crop_side_scales_with_the_box_and_clamps():
    assert crop_side_for(100.0, 70.0) == pytest.approx(250.0)
    assert crop_side_for(10.0, 8.0) == pytest.approx(96.0)
    assert crop_side_for(400.0, 300.0) == pytest.approx(320.0)


def test_crop_window_shifts_inside_the_frame():
    assert crop_window((10.0, 10.0), 200.0, (480, 640)) == (0, 0, 200)
    assert crop_window((630.0, 470.0), 200.0, (480, 640)) == (440, 280, 200)
    # A side larger than the short image edge shrinks to fit.
    assert crop_window((320.0, 240.0), 800.0, (480, 640)) == (80, 0, 480)


def test_crop_mapping_round_trips_and_matches_normalized_labels():
    window = crop_window((410.0, 200.0), 250.0, (480, 640))
    pixels = np.array([[362.0, 206.0], [413.0, 207.0],
                       [423.0, 269.0], [365.0, 268.0]])
    crop = map_to_crop(pixels, window)
    assert np.allclose(map_from_crop(crop, window), pixels)
    # The trainer writes (x - x0) / side; the inference path multiplies back.
    side = float(window[2])
    restored = map_from_crop(crop / side * side, window)
    assert np.allclose(restored, pixels)
