"""Retention observer: state logic, fail-closed paths and synthetic windows.

These tests use synthetic feature windows. They do not measure real slip
accuracy, and they do not use a camera, robot or dataset.
"""

from __future__ import annotations

import pytest

from jcheng_perception_core.retention import (
    STATE_HELD,
    STATE_INVALID,
    STATE_NOT_HELD,
    STATE_OCCLUDED,
    STATE_SLIPPING,
    STATE_UNKNOWN,
    RetentionConfig,
    RetentionFrame,
    observe,
)


def _frame(
    index: int,
    *,
    present=True,
    shift=None,
    grip=True,
    occluded=False,
    confidence=0.9,
    object_id="tray",
    source="tag",
    stamp=None,
    valid=True,
) -> RetentionFrame:
    return RetentionFrame(
        frame_id=index,
        stamp_s=float(index * 0.1 if stamp is None else stamp),
        object_id=object_id,
        object_present=present,
        object_confidence=confidence,
        shift_m=shift,
        gripper_closed=grip,
        occluded=occluded,
        valid=valid,
        source=source,
    )


def _window(count: int, **kwargs) -> tuple:
    return tuple(_frame(index, **kwargs) for index in range(count))


def test_present_and_stable_is_held_with_slip_assessed() -> None:
    result = observe(_window(5, shift=0.0))
    assert result.state == STATE_HELD
    assert result.positive_frames == 5
    assert result.slip_assessed is True
    assert result.shift_m == 0.0


def test_present_without_shift_is_held_but_slip_is_not_assessed() -> None:
    result = observe(_window(5, shift=None))
    assert result.state == STATE_HELD
    assert result.slip_assessed is False
    assert any("slip was not assessed" in item for item in result.limitations)


def test_confirmed_absence_is_not_held() -> None:
    result = observe(_window(4, present=False, shift=None))
    assert result.state == STATE_NOT_HELD
    assert result.absent_frames == 4
    assert result.positive_frames == 0


def test_a_single_missing_frame_is_not_a_drop() -> None:
    frames = list(_window(5, shift=0.0))
    frames[2] = _frame(2, present=None, occluded=True, shift=0.0)
    result = observe(tuple(frames))
    assert result.state != STATE_NOT_HELD


def test_a_window_ending_on_a_single_miss_is_unknown() -> None:
    frames = list(_window(5, shift=0.0))
    frames[-1] = _frame(4, present=False, shift=0.0)
    result = observe(tuple(frames))
    assert result.state == STATE_UNKNOWN
    assert any("single missing frame" in item for item in result.limitations)


def test_occluded_window_is_occluded_not_absent() -> None:
    result = observe(_window(5, present=None, occluded=True))
    assert result.state == STATE_OCCLUDED


def test_monotonic_shift_beyond_threshold_is_slipping() -> None:
    shifts = [0.0, 0.001, 0.002, 0.004, 0.005]
    frames = tuple(_frame(index, shift=value) for index, value in enumerate(shifts))
    result = observe(frames, RetentionConfig(slip_threshold_m=0.003))
    assert result.state == STATE_SLIPPING
    assert result.slip_assessed is True


def test_small_stable_shift_is_held() -> None:
    frames = tuple(_frame(index, shift=0.0002) for index in range(5))
    result = observe(frames, RetentionConfig(slip_threshold_m=0.003))
    assert result.state == STATE_HELD


def test_non_monotonic_shift_is_unknown() -> None:
    shifts = [0.0, 0.004, 0.001, 0.004]
    frames = tuple(_frame(index, shift=value) for index, value in enumerate(shifts))
    result = observe(frames, RetentionConfig(slip_threshold_m=0.003))
    assert result.state == STATE_UNKNOWN
    assert "not monotonic" in result.reason


def test_gripper_closed_does_not_make_an_absent_object_held() -> None:
    result = observe(_window(4, present=False, grip=True))
    assert result.state == STATE_NOT_HELD


def test_visible_object_with_open_gripper_is_unknown() -> None:
    result = observe(_window(5, shift=0.0, grip=False))
    assert result.state == STATE_UNKNOWN
    assert "open" in result.reason


def test_too_few_positive_frames_is_unknown() -> None:
    result = observe(_window(2, shift=0.0))
    assert result.state == STATE_UNKNOWN


def test_out_of_order_timestamps_are_invalid() -> None:
    frames = (
        _frame(0, stamp=0.0),
        _frame(1, stamp=0.2),
        _frame(2, stamp=0.1),
    )
    result = observe(frames)
    assert result.state == STATE_INVALID


def test_mixed_object_identity_is_invalid() -> None:
    frames = (
        _frame(0, object_id="tray"),
        _frame(1, object_id="bottle"),
        _frame(2, object_id="tray"),
    )
    result = observe(frames)
    assert result.state == STATE_INVALID
    assert "mixed object" in result.reason


def test_mixed_source_is_invalid() -> None:
    frames = (
        _frame(0, source="tag"),
        _frame(1, source="detector"),
        _frame(2, source="tag"),
    )
    result = observe(frames)
    assert result.state == STATE_INVALID
    assert "mixed observation" in result.reason


def test_stale_window_is_invalid() -> None:
    frames = tuple(_frame(index, stamp=index * 1.0) for index in range(4))
    result = observe(frames, RetentionConfig(max_window_s=2.0))
    assert result.state == STATE_INVALID


def test_empty_window_is_invalid() -> None:
    result = observe(())
    assert result.state == STATE_INVALID


def test_invalid_frame_is_invalid() -> None:
    frames = list(_window(3, shift=0.0))
    frames[1] = _frame(1, valid=False)
    result = observe(tuple(frames))
    assert result.state == STATE_INVALID


def test_low_confidence_is_not_a_positive() -> None:
    result = observe(_window(5, shift=0.0, confidence=0.1))
    assert result.state == STATE_UNKNOWN


def test_negative_shift_is_invalid() -> None:
    frames = list(_window(3, shift=0.0))
    frames[1] = _frame(1, shift=-0.001)
    result = observe(tuple(frames))
    assert result.state == STATE_INVALID


def test_zero_or_negative_threshold_is_invalid() -> None:
    result = observe(_window(3, shift=0.0), RetentionConfig(slip_threshold_m=0.0))
    assert result.state == STATE_INVALID
