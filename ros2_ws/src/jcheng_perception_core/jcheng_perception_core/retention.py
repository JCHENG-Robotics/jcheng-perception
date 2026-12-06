"""Feature-level object-retention observer.

The observer consumes a time-ordered window of retention features produced by
an acquisition source (a tag detector, an object-presence detector or a future
in-hand observer). It does **not** acquire images, open a camera, publish a
message or command motion, and it is ROS-free.

It deliberately does not treat a gripper close command as evidence of a held
object, and it does not turn one missing detection into a drop. A state is
returned only when the window supports it; otherwise the result is ``UNKNOWN``
or ``INVALID``.

The states are:

``HELD``       the object was observed present and stable across the window;
``NOT_HELD``   the object was absent for the confirmation count;
``SLIPPING``   the relative-motion evidence shows a monotonic displacement
               beyond the caller's threshold;
``OCCLUDED``   the object could not be observed for the whole window;
``UNKNOWN``    the window is insufficient or mixed;
``INVALID``    the window is malformed, stale, out of order or from mixed
               object identities.

A synthetic or feature-only window is not a real slip measurement. The caller
must carry the source and the limitations; the observer never claims a
physical accuracy.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Optional, Tuple

STATE_HELD = 'HELD'
STATE_NOT_HELD = 'NOT_HELD'
STATE_SLIPPING = 'SLIPPING'
STATE_OCCLUDED = 'OCCLUDED'
STATE_UNKNOWN = 'UNKNOWN'
STATE_INVALID = 'INVALID'

STATES = (
    STATE_HELD,
    STATE_NOT_HELD,
    STATE_SLIPPING,
    STATE_OCCLUDED,
    STATE_UNKNOWN,
    STATE_INVALID,
)


@dataclasses.dataclass(frozen=True)
class RetentionFrame:
    """One observation in a retention window.

    ``object_present`` is tri-state: True, False or None (not observed). A
    missing detection is None plus ``occluded=True`` when the source cannot
    see the object; it is not False. ``shift_m`` is the object displacement
    from a calibrated reference in metres; the observer does not invent it.
    ``gripper_closed`` is context only and never a HELD positive.
    """

    frame_id: int
    stamp_s: float
    object_id: str
    object_present: Optional[bool]
    object_confidence: Optional[float] = None
    shift_m: Optional[float] = None
    gripper_closed: Optional[bool] = None
    occluded: bool = False
    valid: bool = True
    source: str = 'unknown'


@dataclasses.dataclass(frozen=True)
class RetentionConfig:
    """Caller-supplied thresholds; none is a universal device constant."""

    max_window_s: float = 2.0
    min_positive_frames: int = 3
    absent_confirm_frames: int = 3
    min_confidence: float = 0.3
    slip_threshold_m: float = 0.003
    monotonic_tolerance_m: float = 0.0005


@dataclasses.dataclass(frozen=True)
class RetentionResult:
    """The classified state and the evidence that produced it."""

    state: str
    reason: str
    positive_frames: int
    absent_frames: int
    occluded_frames: int
    shift_m: Optional[float]
    slip_assessed: bool
    object_id: Optional[str]
    window_start_s: Optional[float]
    window_end_s: Optional[float]
    source: Optional[str]
    limitations: Tuple[str, ...] = ()


class RetentionError(ValueError):
    """A retention window is malformed or inconsistent."""


def _invalid(reason: str, frame_count: int = 0) -> RetentionResult:
    return RetentionResult(
        state=STATE_INVALID,
        reason=reason,
        positive_frames=0,
        absent_frames=0,
        occluded_frames=0,
        shift_m=None,
        slip_assessed=False,
        object_id=None,
        window_start_s=None,
        window_end_s=None,
        source=None,
        limitations=(f'{frame_count} frame(s) inspected',),
    )


def _finite_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _validate(frames: Tuple[RetentionFrame, ...], config: RetentionConfig) -> Optional[str]:
    if not frames:
        return 'the retention window is empty'
    if config.min_positive_frames < 1 or config.absent_confirm_frames < 1:
        return 'the confirmation counts must be positive'
    if config.slip_threshold_m <= 0.0:
        return 'the slip threshold must be positive'
    object_ids = set()
    sources = set()
    previous_stamp = None
    previous_id = None
    for frame in frames:
        if not frame.valid:
            return f'frame {frame.frame_id} is marked invalid'
        if not isinstance(frame.frame_id, int) or isinstance(frame.frame_id, bool):
            return f'frame {frame.frame_id!r} has a non-integer id'
        if previous_id is not None and frame.frame_id <= previous_id:
            return f'frame id {frame.frame_id} is not strictly increasing'
        previous_id = frame.frame_id
        if not _finite_number(frame.stamp_s) or frame.stamp_s < 0:
            return f'frame {frame.frame_id} has an invalid stamp'
        if previous_stamp is not None and frame.stamp_s <= previous_stamp:
            return f'frame {frame.frame_id} stamp is not strictly increasing'
        previous_stamp = frame.stamp_s
        if not frame.object_id:
            return f'frame {frame.frame_id} has no object identity'
        object_ids.add(frame.object_id)
        if frame.source:
            sources.add(frame.source)
        if frame.object_present not in (True, False, None):
            return f'frame {frame.frame_id} object_present is not tri-state'
        if frame.object_confidence is not None:
            if not _finite_number(frame.object_confidence) or not 0.0 <= frame.object_confidence <= 1.0:
                return f'frame {frame.frame_id} confidence is outside [0, 1]'
        if frame.shift_m is not None and (not _finite_number(frame.shift_m) or frame.shift_m < 0.0):
            return f'frame {frame.frame_id} shift is negative or non-finite'
        if frame.gripper_closed is not None and not isinstance(frame.gripper_closed, bool):
            return f'frame {frame.frame_id} gripper_closed is not boolean'
        if not isinstance(frame.occluded, bool):
            return f'frame {frame.frame_id} occluded is not boolean'
    if len(object_ids) != 1:
        return f'mixed object identities: {sorted(object_ids)}'
    if len(sources) > 1:
        return f'mixed observation sources: {sorted(sources)}'
    duration = frames[-1].stamp_s - frames[0].stamp_s
    if duration > config.max_window_s:
        return f'window duration {duration:.3f} s exceeds {config.max_window_s:.3f} s'
    return None


def observe(
    frames: Tuple[RetentionFrame, ...],
    config: Optional[RetentionConfig] = None,
) -> RetentionResult:
    """Classify one retention window. Pure, deterministic and side-effect free."""

    config = config or RetentionConfig()
    frames = tuple(frames)
    problem = _validate(frames, config)
    if problem is not None:
        return _invalid(problem, len(frames))

    positive = [
        frame
        for frame in frames
        if frame.object_present is True
        and not frame.occluded
        and (frame.object_confidence is None or frame.object_confidence >= config.min_confidence)
    ]
    absent = [frame for frame in frames if frame.object_present is False and not frame.occluded]
    occluded = [frame for frame in frames if frame.occluded or frame.object_present is None]
    last = frames[-1]
    object_id = frames[0].object_id
    source = frames[0].source
    start = frames[0].stamp_s
    end = frames[-1].stamp_s

    if len(occluded) == len(frames):
        if occluded and any(frame.occluded for frame in frames):
            return RetentionResult(
                state=STATE_OCCLUDED,
                reason='the object was not observable for the whole window',
                positive_frames=0,
                absent_frames=0,
                occluded_frames=len(occluded),
                shift_m=None,
                slip_assessed=False,
                object_id=object_id,
                window_start_s=start,
                window_end_s=end,
                source=source,
                limitations=('occlusion is not absence',),
            )
        return RetentionResult(
            state=STATE_UNKNOWN,
            reason='no observation source produced a presence decision',
            positive_frames=0,
            absent_frames=0,
            occluded_frames=len(occluded),
            shift_m=None,
            slip_assessed=False,
            object_id=object_id,
            window_start_s=start,
            window_end_s=end,
            source=source,
            limitations=('a missing feature is not a missing object',),
        )

    confirm = config.absent_confirm_frames
    tail = frames[-confirm:]
    if len(tail) == confirm and all(
        frame.object_present is False and not frame.occluded for frame in tail
    ):
        return RetentionResult(
            state=STATE_NOT_HELD,
            reason=f'the object was absent for {confirm} consecutive frame(s)',
            positive_frames=len(positive),
            absent_frames=len(absent),
            occluded_frames=len(occluded),
            shift_m=positive[-1].shift_m if positive and positive[-1].shift_m is not None else None,
            slip_assessed=False,
            object_id=object_id,
            window_start_s=start,
            window_end_s=end,
            source=source,
            limitations=(),
        )

    if last.object_present is not True or last.occluded:
        return RetentionResult(
            state=STATE_UNKNOWN,
            reason='the window ends with a missing or occluded observation, not a confirmed absence',
            positive_frames=len(positive),
            absent_frames=len(absent),
            occluded_frames=len(occluded),
            shift_m=positive[-1].shift_m if positive and positive[-1].shift_m is not None else None,
            slip_assessed=False,
            object_id=object_id,
            window_start_s=start,
            window_end_s=end,
            source=source,
            limitations=('a single missing frame is not a drop',),
        )

    if len(positive) < config.min_positive_frames:
        return RetentionResult(
            state=STATE_UNKNOWN,
            reason=f'only {len(positive)} positive frame(s); {config.min_positive_frames} required',
            positive_frames=len(positive),
            absent_frames=len(absent),
            occluded_frames=len(occluded),
            shift_m=None,
            slip_assessed=False,
            object_id=object_id,
            window_start_s=start,
            window_end_s=end,
            source=source,
            limitations=(),
        )

    if last.gripper_closed is False:
        return RetentionResult(
            state=STATE_UNKNOWN,
            reason='the object is visible while the gripper is reported open; it may be resting',
            positive_frames=len(positive),
            absent_frames=len(absent),
            occluded_frames=len(occluded),
            shift_m=positive[-1].shift_m if positive[-1].shift_m is not None else None,
            slip_assessed=False,
            object_id=object_id,
            window_start_s=start,
            window_end_s=end,
            source=source,
            limitations=('an open gripper is not a retention claim',),
        )

    shifts = [frame.shift_m for frame in positive if frame.shift_m is not None]
    slip_assessed = len(shifts) >= 3
    shift_value = shifts[-1] if shifts else None
    if slip_assessed:
        monotonic = all(
            later >= earlier - config.monotonic_tolerance_m
            for earlier, later in zip(shifts, shifts[1:])
        )
        total = shifts[-1] - shifts[0]
        if monotonic and total > config.slip_threshold_m:
            return RetentionResult(
                state=STATE_SLIPPING,
                reason=(
                    f'the relative shift increased by {total:.4f} m over {len(shifts)} '
                    f'samples (threshold {config.slip_threshold_m:.4f} m)'
                ),
                positive_frames=len(positive),
                absent_frames=len(absent),
                occluded_frames=len(occluded),
                shift_m=shift_value,
                slip_assessed=True,
                object_id=object_id,
                window_start_s=start,
                window_end_s=end,
                source=source,
                limitations=(),
            )
        if not monotonic:
            return RetentionResult(
                state=STATE_UNKNOWN,
                reason='the relative shift is not monotonic; the motion is not a slip trend',
                positive_frames=len(positive),
                absent_frames=len(absent),
                occluded_frames=len(occluded),
                shift_m=shift_value,
                slip_assessed=True,
                object_id=object_id,
                window_start_s=start,
                window_end_s=end,
                source=source,
                limitations=('non-monotonic motion needs a different evidence source',),
            )

    limitations = []
    if not slip_assessed:
        limitations.append('slip was not assessed; fewer than 3 relative-motion samples')
    if last.gripper_closed is None:
        limitations.append('the gripper state was not reported; presence is the only evidence')
    return RetentionResult(
        state=STATE_HELD,
        reason='the object was observed present and stable across the window',
        positive_frames=len(positive),
        absent_frames=len(absent),
        occluded_frames=len(occluded),
        shift_m=shift_value,
        slip_assessed=slip_assessed,
        object_id=object_id,
        window_start_s=start,
        window_end_s=end,
        source=source,
        limitations=tuple(limitations),
    )
