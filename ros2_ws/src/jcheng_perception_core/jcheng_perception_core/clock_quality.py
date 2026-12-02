"""Clock-domain registry and timestamp quality for perception inputs.

This module is deliberately ROS-free. It answers one question for every input
sample: *which clock produced this stamp, how was it related to robot time, and
how uncertain is that relation?*

The model has three clock domains and four quality levels:

* ``robot`` — the robot/edge monotonic clock. A sample in this domain can be
  ``LOCAL_QUALIFIED``.
* ``external_affine`` — another host's clock related to robot time by a
  calibrated affine mapping (offset + drift). It never self-promotes above
  ``AFFINE_MAPPED``, however small the residual looks.
* ``receipt_only`` — no capture clock is available; only the local receipt
  time is known. The best possible quality is ``RECEIPT_ESTIMATED``.

A registry rejects a sample whose uncertainty or drift exceeds the configured
budget instead of clamping or silently downgrading it. This is the R5 rule:
over-limit means "do not use this timestamp", not "use it with a warning".
"""

from __future__ import annotations

import dataclasses
import enum
import math
import re
from typing import Dict, Optional

_HEX64 = re.compile(r'^[0-9a-f]{64}$')

DEFAULT_MAX_UNCERTAINTY_NS = 20_000_000  # 20 ms; a design budget, not measured
DEFAULT_MAX_DRIFT_PPM = 1000.0  # 0.1 %

_PPM = 1e-6


class ClockDomain(str, enum.Enum):
    """Which clock produced a stamp."""

    ROBOT = 'robot'
    EXTERNAL_AFFINE = 'external_affine'
    RECEIPT_ONLY = 'receipt_only'


class TimeQuality(enum.IntEnum):
    """Timestamp quality, ordered from worst to best.

    The numeric values are the provisional C4 wire encoding. They are local to
    this repository until a second consumer justifies a ``jcheng-interfaces``
    contract change.
    """

    UNKNOWN = 0
    RECEIPT_ESTIMATED = 1
    AFFINE_MAPPED = 2
    LOCAL_QUALIFIED = 3


class TimeQualityError(ValueError):
    """A timestamp cannot be qualified under the configured budget."""

    def __init__(self, code: str, message: str) -> None:
        self.code = str(code)
        super().__init__(message)


@dataclasses.dataclass(frozen=True)
class QualifiedStamp:
    """A timestamp expressed in robot time with its quality and uncertainty."""

    clock_id: str
    domain: ClockDomain
    quality: TimeQuality
    stamp_ns: int
    source_stamp_ns: int
    uncertainty_ns: int

    def to_dict(self) -> dict:
        """Return a JSON-friendly view for logs and status surfaces."""
        return {
            'clock_id': self.clock_id,
            'domain': self.domain.value,
            'quality': self.quality.name.lower(),
            'quality_code': int(self.quality),
            'stamp_ns': int(self.stamp_ns),
            'source_stamp_ns': int(self.source_stamp_ns),
            'uncertainty_ns': int(self.uncertainty_ns),
        }


@dataclasses.dataclass(frozen=True)
class AffineClockMapping:
    """An affine relation between an external clock and robot time.

    ``offset_ns`` is ``robot - source`` at ``anchor_source_ns``. ``drift_ppm``
    is the estimated rate error; it is applied to the distance from the anchor.
    ``residual_ns`` is the calibration residual (a bound, not a standard
    deviation) and is added to every mapped stamp's uncertainty.
    """

    offset_ns: int
    drift_ppm: float = 0.0
    residual_ns: int = 0
    anchor_source_ns: int = 0

    def __post_init__(self) -> None:
        if not math.isfinite(float(self.drift_ppm)):
            raise ValueError('drift_ppm must be finite')
        if int(self.residual_ns) < 0:
            raise ValueError('residual_ns must be non-negative')

    def map(self, source_ns: int) -> tuple[int, int]:
        """Return ``(robot_ns, extra_uncertainty_ns)`` for a source stamp."""
        source_ns = int(source_ns)
        delta = source_ns - int(self.anchor_source_ns)
        correction = int(round(delta * float(self.drift_ppm) * _PPM))
        drift_bound = int(math.ceil(abs(float(self.drift_ppm)) * abs(delta) * _PPM))
        return (
            source_ns + int(self.offset_ns) + correction,
            drift_bound + int(self.residual_ns),
        )


@dataclasses.dataclass(frozen=True)
class ClockSpec:
    """Registration of one clock and its admissible quality.

    The quality/domain combination is fixed at registration:

    * ``LOCAL_QUALIFIED`` only for ``robot`` and without a mapping;
    * ``AFFINE_MAPPED`` only for ``external_affine`` and with a mapping;
    * ``RECEIPT_ESTIMATED`` only for ``receipt_only`` and without a mapping;
    * ``UNKNOWN`` is a diagnostics-only entry and must not carry a mapping.
    """

    clock_id: str
    domain: ClockDomain
    quality: TimeQuality
    uncertainty_ns: int = 0
    mapping: Optional[AffineClockMapping] = None

    def __post_init__(self) -> None:
        clock_id = str(self.clock_id)
        if not clock_id.strip():
            raise ValueError('clock_id is required')
        domain = self.domain if isinstance(self.domain, ClockDomain) else ClockDomain(str(self.domain))
        quality = (
            self.quality
            if isinstance(self.quality, TimeQuality)
            else TimeQuality(int(self.quality))
        )
        object.__setattr__(self, 'clock_id', clock_id)
        object.__setattr__(self, 'domain', domain)
        object.__setattr__(self, 'quality', quality)
        if int(self.uncertainty_ns) < 0:
            raise ValueError('uncertainty_ns must be non-negative')
        if quality is TimeQuality.LOCAL_QUALIFIED:
            if domain is not ClockDomain.ROBOT:
                raise ValueError('LOCAL_QUALIFIED requires the robot domain')
            if self.mapping is not None:
                raise ValueError('LOCAL_QUALIFIED must not carry a mapping')
        elif quality is TimeQuality.AFFINE_MAPPED:
            if domain is not ClockDomain.EXTERNAL_AFFINE:
                raise ValueError('AFFINE_MAPPED requires the external_affine domain')
            if self.mapping is None:
                raise ValueError('AFFINE_MAPPED requires a mapping')
        elif quality is TimeQuality.RECEIPT_ESTIMATED:
            if domain is not ClockDomain.RECEIPT_ONLY:
                raise ValueError('RECEIPT_ESTIMATED requires the receipt_only domain')
            if self.mapping is not None:
                raise ValueError('RECEIPT_ESTIMATED must not carry a mapping')
        elif self.mapping is not None:
            raise ValueError('UNKNOWN must not carry a mapping')


@dataclasses.dataclass(frozen=True)
class MediaReference:
    """A local reference to one media sample (C4 shape, not a contract yet).

    ``capture_ts_ns`` is in robot time when the quality is better than
    ``RECEIPT_ESTIMATED``; for a receipt estimate it equals the receipt time
    and the quality says so. ``source_ts_ns`` keeps the raw source-clock stamp
    for traceability.
    """

    sensor_id: str
    sequence_id: int
    capture_ts_ns: int
    receipt_ts_ns: int
    quality: TimeQuality
    uncertainty_ns: int
    sha256: str = ''
    source_ts_ns: int = 0

    def __post_init__(self) -> None:
        if not str(self.sensor_id).strip():
            raise ValueError('sensor_id is required')
        if int(self.sequence_id) < 0:
            raise ValueError('sequence_id must be non-negative')
        if int(self.capture_ts_ns) < 0 or int(self.receipt_ts_ns) < 0:
            raise ValueError('timestamps must be non-negative')
        if int(self.uncertainty_ns) < 0:
            raise ValueError('uncertainty_ns must be non-negative')
        quality = (
            self.quality
            if isinstance(self.quality, TimeQuality)
            else TimeQuality(int(self.quality))
        )
        object.__setattr__(self, 'quality', quality)
        digest = str(self.sha256)
        if digest and not _HEX64.match(digest):
            raise ValueError('sha256 must be 64 lowercase hex characters')
        object.__setattr__(self, 'sha256', digest)

    @classmethod
    def from_qualified(
        cls,
        qualified: QualifiedStamp,
        *,
        sensor_id: str,
        sequence_id: int,
        receipt_ts_ns: int,
        sha256: str = '',
    ) -> 'MediaReference':
        """Build a reference from a qualified capture stamp."""
        return cls(
            sensor_id=sensor_id,
            sequence_id=int(sequence_id),
            capture_ts_ns=int(qualified.stamp_ns),
            receipt_ts_ns=int(receipt_ts_ns),
            quality=qualified.quality,
            uncertainty_ns=int(qualified.uncertainty_ns),
            sha256=sha256,
            source_ts_ns=int(qualified.source_stamp_ns),
        )

    def to_dict(self) -> dict:
        """Return a JSON-friendly view for logs and status surfaces."""
        return {
            'sensor_id': self.sensor_id,
            'sequence_id': int(self.sequence_id),
            'capture_ts_ns': int(self.capture_ts_ns),
            'receipt_ts_ns': int(self.receipt_ts_ns),
            'source_ts_ns': int(self.source_ts_ns),
            'quality': self.quality.name.lower(),
            'quality_code': int(self.quality),
            'uncertainty_ns': int(self.uncertainty_ns),
            'sha256': self.sha256,
        }


class ClockRegistry:
    """Register clock relations and qualify stamps under a fixed budget.

    Registration is fail-fast: an unreachable quality/domain combination,
    duplicate id, excessive drift or an already-over-budget base uncertainty is
    rejected. Qualification is fail-closed: an unknown clock, a missing capture
    clock, or a mapped uncertainty above ``max_uncertainty_ns`` raises instead
    of returning a downgraded stamp.
    """

    def __init__(
        self,
        max_uncertainty_ns: int = DEFAULT_MAX_UNCERTAINTY_NS,
        max_drift_ppm: float = DEFAULT_MAX_DRIFT_PPM,
    ) -> None:
        if int(max_uncertainty_ns) <= 0:
            raise ValueError('max_uncertainty_ns must be positive')
        if not math.isfinite(float(max_drift_ppm)) or float(max_drift_ppm) < 0:
            raise ValueError('max_drift_ppm must be finite and non-negative')
        self.max_uncertainty_ns = int(max_uncertainty_ns)
        self.max_drift_ppm = float(max_drift_ppm)
        self._clocks: Dict[str, ClockSpec] = {}

    def __contains__(self, clock_id: str) -> bool:
        return str(clock_id) in self._clocks

    def __len__(self) -> int:
        return len(self._clocks)

    @property
    def clocks(self) -> tuple[ClockSpec, ...]:
        """Return the registered clocks in insertion order."""
        return tuple(self._clocks.values())

    def register(self, spec: ClockSpec) -> ClockSpec:
        """Register a clock; duplicates and over-budget entries are rejected."""
        if spec.clock_id in self._clocks:
            raise TimeQualityError(
                'CLOCK_ALREADY_REGISTERED',
                f'clock {spec.clock_id!r} is already registered',
            )
        if int(spec.uncertainty_ns) > self.max_uncertainty_ns:
            raise TimeQualityError(
                'UNCERTAINTY_EXCEEDED',
                f'base uncertainty {spec.uncertainty_ns} ns exceeds '
                f'{self.max_uncertainty_ns} ns',
            )
        if spec.mapping is not None and abs(float(spec.mapping.drift_ppm)) > self.max_drift_ppm:
            raise TimeQualityError(
                'DRIFT_EXCEEDED',
                f'drift {spec.mapping.drift_ppm} ppm exceeds {self.max_drift_ppm} ppm',
            )
        self._clocks[spec.clock_id] = spec
        return spec

    def unregister(self, clock_id: str) -> bool:
        """Remove a clock; return whether it existed."""
        return self._clocks.pop(str(clock_id), None) is not None

    def get(self, clock_id: str) -> ClockSpec:
        """Return a registration or raise ``UNKNOWN_CLOCK``."""
        spec = self._clocks.get(str(clock_id))
        if spec is None:
            raise TimeQualityError(
                'UNKNOWN_CLOCK', f'clock {clock_id!r} is not registered'
            )
        return spec

    def qualify(self, clock_id: str, source_ns: int) -> QualifiedStamp:
        """Qualify a capture stamp in robot time.

        ``receipt_only`` clocks have no capture stamp; call
        :meth:`qualify_receipt` instead. A receipt estimate is never returned
        from this method.
        """
        spec = self.get(clock_id)
        source_ns = int(source_ns)
        if source_ns < 0:
            raise TimeQualityError('INVALID_TIMESTAMP', 'timestamp must be non-negative')
        if spec.quality is TimeQuality.UNKNOWN:
            raise TimeQualityError(
                'UNQUALIFIED_CLOCK',
                f'clock {spec.clock_id!r} has no usable capture time',
            )
        if spec.quality is TimeQuality.RECEIPT_ESTIMATED:
            raise TimeQualityError(
                'NO_CAPTURE_TIME',
                f'clock {spec.clock_id!r} only has receipt time; use qualify_receipt()',
            )
        if spec.quality is TimeQuality.LOCAL_QUALIFIED:
            uncertainty = int(spec.uncertainty_ns)
            self._check_sample(spec, uncertainty)
            return QualifiedStamp(
                clock_id=spec.clock_id,
                domain=spec.domain,
                quality=spec.quality,
                stamp_ns=source_ns,
                source_stamp_ns=source_ns,
                uncertainty_ns=uncertainty,
            )
        assert spec.mapping is not None  # guaranteed by ClockSpec validation
        mapped_ns, mapping_uncertainty = spec.mapping.map(source_ns)
        uncertainty = int(spec.uncertainty_ns) + int(mapping_uncertainty)
        self._check_sample(spec, uncertainty)
        return QualifiedStamp(
            clock_id=spec.clock_id,
            domain=spec.domain,
            quality=TimeQuality.AFFINE_MAPPED,
            stamp_ns=mapped_ns,
            source_stamp_ns=source_ns,
            uncertainty_ns=uncertainty,
        )

    def qualify_receipt(self, clock_id: str, receipt_ns: int) -> QualifiedStamp:
        """Qualify a receipt-only stamp; never better than RECEIPT_ESTIMATED."""
        spec = self.get(clock_id)
        receipt_ns = int(receipt_ns)
        if receipt_ns < 0:
            raise TimeQualityError('INVALID_TIMESTAMP', 'timestamp must be non-negative')
        if spec.quality is not TimeQuality.RECEIPT_ESTIMATED:
            raise TimeQualityError(
                'NOT_RECEIPT_ONLY',
                f'clock {spec.clock_id!r} has a capture clock; use qualify()',
            )
        uncertainty = int(spec.uncertainty_ns)
        self._check_sample(spec, uncertainty)
        return QualifiedStamp(
            clock_id=spec.clock_id,
            domain=spec.domain,
            quality=TimeQuality.RECEIPT_ESTIMATED,
            stamp_ns=receipt_ns,
            source_stamp_ns=receipt_ns,
            uncertainty_ns=uncertainty,
        )

    def _check_sample(self, spec: ClockSpec, uncertainty_ns: int) -> None:
        if int(uncertainty_ns) > self.max_uncertainty_ns:
            raise TimeQualityError(
                'UNCERTAINTY_EXCEEDED',
                f'clock {spec.clock_id!r} uncertainty {uncertainty_ns} ns '
                f'exceeds {self.max_uncertainty_ns} ns',
            )
