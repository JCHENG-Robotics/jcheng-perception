"""Plane-correction fitting: model recovery, leave-one-out and the gate rules."""

import numpy as np
import pytest

from jcheng_perception_core.plane_calib import (
    PlaneCalibError,
    evaluate_holdout,
    fit_plane_correction,
    recommend,
    tray_center_from_edge_touches,
)


def _rotation(angle_deg):
    angle = np.radians(angle_deg)
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def _truth(raw, scale=1.0, rotation_deg=0.0, offset=(0.0, 0.0)):
    return scale * np.asarray(raw) @ _rotation(rotation_deg).T + np.asarray(
        offset)


def _grid():
    return np.array([
        [0.20, -0.10], [0.20, 0.10], [0.28, 0.00],
        [0.35, -0.08], [0.35, 0.12], [0.26, 0.18],
    ])


def test_identity_is_the_floor_when_the_points_agree():
    raw = _grid()
    calibration = fit_plane_correction(raw, raw.copy())
    assert calibration.fits['identity'].max_mm == pytest.approx(0.0)
    assert calibration.fits['translation'].max_mm == pytest.approx(0.0)
    model, reasons = recommend(calibration.fits)
    assert model == 'translation'
    assert reasons


def test_a_constant_offset_is_recovered_exactly():
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.004))
    calibration = fit_plane_correction(raw, truth)
    translation = calibration.fits['translation']
    assert translation.offset_m == pytest.approx([0.027, 0.004], abs=1e-9)
    assert translation.max_mm < 1e-6
    # a constant offset must not look like a scale or a rotation
    similarity = calibration.fits['similarity']
    assert similarity.scale == pytest.approx(1.0, abs=1e-9)
    assert similarity.rotation_deg == pytest.approx(0.0, abs=1e-6)
    model, _ = recommend(calibration.fits)
    assert model == 'translation'


def test_a_scale_error_is_not_mistaken_for_an_offset():
    raw = _grid()
    centre = np.array([0.2434, 0.0213])   # the measured ground principal point
    truth = centre + 1.19 * (raw - centre)
    calibration = fit_plane_correction(raw, truth)
    similarity = calibration.fits['similarity']
    assert similarity.scale == pytest.approx(1.19, abs=1e-6)
    assert similarity.max_mm < 1e-6
    # the translation model leaves a residual that grows with distance
    assert calibration.fits['translation'].max_mm > 5.0
    assert calibration.fits['translation'].rms_mm > 2.0
    model, reasons = recommend(calibration.fits)
    assert model == 'similarity'
    assert any('scale' in reason for reason in reasons)
    assert any('1.1900' in reason for reason in reasons)


def test_a_rotation_is_not_mistaken_for_an_offset():
    raw = _grid()
    truth = _truth(raw, rotation_deg=1.5)
    calibration = fit_plane_correction(raw, truth)
    assert calibration.fits['similarity'].rotation_deg == pytest.approx(1.5)
    model, _ = recommend(calibration.fits)
    assert model == 'similarity'


def test_leave_one_out_exposes_a_bad_truth_point():
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.0))
    truth[2] += [0.0, 0.03]          # one point is 30 mm off
    calibration = fit_plane_correction(raw, truth)
    translation = calibration.fits['translation']
    assert translation.loo_max_mm is not None
    assert translation.loo_max_mm > translation.max_mm
    model, _ = recommend(calibration.fits)
    assert model == 'inconclusive'


def test_truth_noise_relaxes_the_gate():
    """Hand-guided truth is worth a few mm; the gate must follow it."""
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.0))
    noise = np.random.default_rng(7).normal(0.0, 0.004, truth.shape)
    noisy = truth + noise
    calibration = fit_plane_correction(raw, noisy)
    assert calibration.fits['translation'].max_mm > 3.0
    model, _ = recommend(calibration.fits)
    assert model != 'translation'
    model, reasons = recommend(calibration.fits, truth_sigma_mm=4.0)
    assert model == 'translation'
    assert any('sigma' in reason for reason in reasons)
    # a richer model must not be chosen for an improvement inside the noise
    assert calibration.fits['similarity'].max_mm < calibration.fits[
        'translation'].max_mm


def test_too_few_points_skip_the_richer_models():
    raw = np.array([[0.20, 0.0], [0.30, 0.0]])
    truth = raw + 0.02
    calibration = fit_plane_correction(raw, truth)
    assert 'similarity' in calibration.errors
    assert 'affine' in calibration.errors
    assert calibration.fits['translation'].max_mm < 1e-9


def test_affine_needs_five_points():
    raw = _grid()
    calibration = fit_plane_correction(raw, raw + 0.01)
    assert 'affine' in calibration.fits
    assert calibration.fits['affine'].max_mm < 1e-9


def test_mismatched_shapes_are_rejected():
    with pytest.raises(PlaneCalibError, match='same shape'):
        fit_plane_correction(np.zeros((3, 2)), np.zeros((2, 2)))


def test_coincident_points_are_reported_not_fitted():
    raw = np.zeros((3, 2))
    calibration = fit_plane_correction(raw, raw + 0.01)
    assert 'coincident' in calibration.errors['similarity']
    assert calibration.fits['translation'].max_mm < 1e-9


def test_apply_round_trips_the_translation():
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.0))
    fit = fit_plane_correction(raw, truth).fits['translation']
    assert fit.apply(raw) == pytest.approx(truth)


def _tray_edges(centre, yaw_deg, length=0.128, width=0.086):
    """Return one point on the detector's far edge and one on the right edge."""
    yaw = np.radians(yaw_deg)
    u = np.array([np.cos(yaw), np.sin(yaw)])
    v = np.array([-np.sin(yaw), np.cos(yaw)])
    # far edge: c - u*length/2, at an arbitrary position along the edge
    far = centre - u * length / 2.0 + v * 0.02
    right = centre + v * width / 2.0 + u * 0.03
    return far, right


def test_edge_touches_recover_the_centre():
    centre = np.array([0.235, 0.148])
    far, right = _tray_edges(centre, -2.15)
    result = tray_center_from_edge_touches(far, right, -2.15)
    assert result == pytest.approx(centre, abs=1e-9)


def test_edge_touches_need_the_right_yaw():
    centre = np.array([0.235, 0.148])
    far, right = _tray_edges(centre, -2.15)
    result = tray_center_from_edge_touches(far, right, -8.0)
    assert np.linalg.norm(result - centre) > 0.002


def test_edge_touches_reject_a_misidentified_edge():
    centre = np.array([0.235, 0.148])
    far, _right = _tray_edges(centre, -2.15)
    wrong = centre + np.array([0.0, 0.20])      # not on the right edge
    with pytest.raises(PlaneCalibError, match='check which edges'):
        tray_center_from_edge_touches(
            far, wrong, -2.15, reference_m=centre)


def test_holdout_scoring_uses_unseen_points():
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.0))
    fit = fit_plane_correction(raw[:5], truth[:5]).fits['translation']
    holdout = evaluate_holdout(fit, raw[5:], truth[5:])
    assert holdout.samples == 1
    assert holdout.max_mm < 1e-6


def test_a_failing_holdout_blocks_a_translation():
    raw = _grid()
    truth = _truth(raw, offset=(0.027, 0.0))
    calibration = fit_plane_correction(raw[:5], truth[:5])
    fit = calibration.fits['translation']
    bad = truth[5:] + np.array([0.0, 0.030])       # 30 mm off on the last point
    holdout = evaluate_holdout(fit, raw[5:], bad[5 - 5:])
    model, reasons = recommend(calibration.fits, truth_sigma_mm=2.0,
                               holdout=holdout)
    assert model != 'translation'
    assert any('holdout' in reason for reason in reasons)


def test_two_points_cannot_claim_a_similarity():
    """A 2-point similarity is exact by construction; the gate must refuse it."""
    raw = np.array([[0.20, 0.0], [0.34, 0.0]])
    truth = raw + np.array([0.02, -0.01])
    calibration = fit_plane_correction(raw, truth)
    assert 'similarity' not in calibration.fits        # needs 3 samples
    model, _ = recommend(calibration.fits, truth_sigma_mm=5.0)
    assert model in ('translation', 'inconclusive')
