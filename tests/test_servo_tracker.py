"""Servo tracker tests: constant velocity, yaw branch, coast/lost bounds."""

import math

import numpy as np
import pytest

from jcheng_perception_core.servo_tracker import (
    PoseTracker,
    TrackerError,
    align_yaw,
    wrap_half_pi,
)


def run_constant_velocity(tracker, duration_s=1.0, rate_hz=10.0,
                          velocity=(0.10, -0.05), origin=(0.24, 0.12),
                          yaw=0.2, yaw_rate=0.3, noise_m=0.0005,
                          noise_yaw=0.002, seed=0):
    """Feed a straight-line trajectory and return the last measurement."""
    rng = np.random.default_rng(seed)
    period = 1.0 / rate_hz
    last = None
    for index in range(int(round(duration_s * rate_hz))):
        stamp = int(round(index * period * 1e9))
        position = np.array(origin) + np.array(velocity) * (index * period)
        position = position + rng.normal(0.0, noise_m, 2)
        measurement_yaw = yaw + yaw_rate * index * period + rng.normal(
            0.0, noise_yaw)
        tracker.update(position, measurement_yaw, stamp)
        last = (position, measurement_yaw, stamp)
    return last


def test_constant_velocity_prediction_beats_zero_order_hold():
    tracker = PoseTracker()
    position, measurement_yaw, stamp = run_constant_velocity(tracker)
    target = stamp + int(0.1e9)
    predicted = tracker.predict(target)
    true_position = position + np.array([0.10, -0.05]) * 0.1
    prediction_error = float(np.linalg.norm(predicted.position_m
                                            - true_position))
    hold_error = float(np.linalg.norm(position - true_position))
    assert prediction_error < 0.002
    assert prediction_error < 0.25 * hold_error
    assert predicted.velocity_mps[0] == pytest.approx(0.10, abs=0.01)
    assert predicted.yaw_rate_rad_s == pytest.approx(0.3, abs=0.05)
    assert predicted.valid and not predicted.coasting


def test_prediction_at_200ms_still_beats_hold():
    tracker = PoseTracker()
    position, _, stamp = run_constant_velocity(tracker)
    predicted = tracker.predict(stamp + int(0.2e9))
    true_position = position + np.array([0.10, -0.05]) * 0.2
    assert float(np.linalg.norm(predicted.position_m - true_position)) < 0.004


def test_yaw_is_aligned_mod_pi():
    assert align_yaw(0.05, 3.10) == pytest.approx(0.05 + math.pi)
    # -3.10 + 2pi is the pi-equivalent nearest to 3.13.
    assert align_yaw(-3.10, 3.13) == pytest.approx(-3.10 + 2.0 * math.pi, abs=0.01)
    assert wrap_half_pi(math.pi - 0.01) == pytest.approx(-0.01)


def test_yaw_wrap_does_not_jump():
    tracker = PoseTracker()
    # The same physical yaw expressed on two branches of the rectangle angle.
    for index, measurement in enumerate((3.10, -3.10, 3.12, -3.12, 3.14)):
        tracker.update([0.2, 0.1], measurement, int(index * 0.1e9))
    state = tracker.predict(int(0.4e9))
    assert abs(state.yaw_rad) < 0.1  # equivalent to +-pi, not a 6 rad jump
    assert abs(state.yaw_rate_rad_s) < 2.0


def test_coast_and_lost_are_bounded():
    tracker = PoseTracker(coast_s=0.30, lost_s=0.80)
    tracker.update([0.2, 0.1], 0.0, 0)
    near = tracker.predict(int(0.1e9))
    assert near.valid and not near.coasting
    coasting = tracker.predict(int(0.5e9))
    assert coasting.valid and coasting.coasting
    assert coasting.source_age_s == pytest.approx(0.5)
    lost = tracker.predict(int(1.0e9))
    assert not lost.valid
    assert lost.source_age_s == pytest.approx(1.0)


def test_backwards_timestamps_are_rejected():
    tracker = PoseTracker()
    tracker.update([0.2, 0.1], 0.0, int(1.0e9))
    with pytest.raises(TrackerError):
        tracker.update([0.2, 0.1], 0.0, int(0.5e9))
    with pytest.raises(TrackerError):
        tracker.predict(int(0.5e9))


def test_initial_update_and_reset():
    tracker = PoseTracker()
    with pytest.raises(TrackerError):
        tracker.predict(0)
    state = tracker.update([0.2, 0.1], 0.0, 0)
    assert state.valid and state.source_age_s == 0.0
    tracker.reset()
    with pytest.raises(TrackerError):
        tracker.predict(0)


def test_update_rejects_bad_measurements():
    tracker = PoseTracker()
    with pytest.raises(TrackerError):
        tracker.update([0.2], 0.0, 0)
    with pytest.raises(TrackerError):
        tracker.update([0.2, float('nan')], 0.0, 0)
    with pytest.raises(TrackerError):
        tracker.update([0.2, 0.1], float('inf'), 0)


def test_covariance_stays_symmetric_and_grows_while_coasting():
    tracker = PoseTracker()
    run_constant_velocity(tracker, duration_s=0.5)
    fresh = tracker.predict(tracker.last_update_ns)
    coasting = tracker.predict(tracker.last_update_ns + int(0.5e9))
    assert np.allclose(fresh.covariance, fresh.covariance.T)
    assert np.allclose(coasting.covariance, coasting.covariance.T)
    assert np.trace(coasting.covariance) > np.trace(fresh.covariance)


def test_hold_gate_keeps_the_pose_below_the_speed_threshold():
    tracker = PoseTracker()
    position, _, stamp = run_constant_velocity(tracker)
    base = tracker.predict(stamp)
    held = tracker.predict(stamp + int(0.1e9), hold_below_mps=0.2)
    assert np.allclose(held.position_m, base.position_m)
    assert np.allclose(held.velocity_mps, base.velocity_mps)


def test_hold_gate_extrapolates_above_the_speed_threshold():
    tracker = PoseTracker()
    position, _, stamp = run_constant_velocity(tracker)
    predicted = tracker.predict(stamp + int(0.1e9), hold_below_mps=0.05)
    moved = float(np.linalg.norm(predicted.position_m - position))
    assert moved == pytest.approx(math.hypot(0.10, 0.05) * 0.1, abs=0.003)


def test_shadow_tracker_records_prediction_before_update():
    from jcheng_perception_core.servo_tracker import ShadowTracker

    shadow = ShadowTracker(hold_below_mps=0.0)
    records = []
    for index in range(6):
        stamp = int(index * 0.1e9)
        position = np.array([0.20 + 0.01 * index, 0.12 - 0.005 * index])
        records.append(shadow.observe(position, 0.1, stamp))
    last = records[-1]
    assert last['measured'] is True
    assert last['valid'] is True
    assert last['prediction_mm'] < 0.02  # a 10 mm/100 ms step, not held
    assert last['speed_mps'] == pytest.approx(math.hypot(0.10, 0.05),
                                              abs=0.02)


def test_shadow_tracker_miss_holds_and_reports_age():
    from jcheng_perception_core.servo_tracker import ShadowTracker

    shadow = ShadowTracker()
    shadow.observe([0.2, 0.1], 0.0, 0)
    shadow.observe([0.201, 0.1], 0.0, int(0.1e9))
    record = shadow.miss(int(0.45e9), 'fusion rejected')
    assert record['measured'] is False
    assert record['valid'] is True
    assert record['coasting'] is True
    assert record['source_age_s'] == pytest.approx(0.35)
    assert record['reason'] == 'fusion rejected'
    assert record['held_position_m'] is not None


def test_shadow_tracker_resets_on_a_backwards_stamp():
    from jcheng_perception_core.servo_tracker import ShadowTracker

    shadow = ShadowTracker()
    shadow.observe([0.2, 0.1], 0.0, int(1.0e9))
    record = shadow.observe([0.21, 0.1], 0.0, int(0.5e9))
    assert record.get('reset') is True
    assert record['valid'] is True
    assert np.linalg.norm(record['velocity_mps']) < 1e-9


def test_shadow_yaw_error_is_modulo_pi():
    from jcheng_perception_core.servo_tracker import ShadowTracker

    assert ShadowTracker._yaw_error_deg(0.0, math.pi) == pytest.approx(0.0)
    assert ShadowTracker._yaw_error_deg(0.0, math.pi / 2.0) == pytest.approx(90.0)
