"""Clock registry, timestamp quality and media-reference tests."""

import pytest

from jcheng_perception_core import (
    AffineClockMapping,
    ClockDomain,
    ClockRegistry,
    ClockSpec,
    MediaReference,
    TimeQuality,
    TimeQualityError,
)


def _registry(**overrides):
    values = {'max_uncertainty_ns': 1_000_000, 'max_drift_ppm': 500.0}
    values.update(overrides)
    return ClockRegistry(**values)


def _affine_mapping(**overrides):
    values = {
        'offset_ns': 1_000_000,
        'drift_ppm': 100.0,
        'residual_ns': 200_000,
        'anchor_source_ns': 0,
    }
    values.update(overrides)
    return AffineClockMapping(**values)


def _affine_spec(**overrides):
    values = {
        'clock_id': 'cam0',
        'domain': ClockDomain.EXTERNAL_AFFINE,
        'quality': TimeQuality.AFFINE_MAPPED,
        'uncertainty_ns': 50_000,
        'mapping': _affine_mapping(),
    }
    values.update(overrides)
    return ClockSpec(**values)


def test_local_qualified_stamp_is_unchanged():
    registry = _registry()
    registry.register(
        ClockSpec(
            clock_id='robot',
            domain=ClockDomain.ROBOT,
            quality=TimeQuality.LOCAL_QUALIFIED,
            uncertainty_ns=1_000,
        )
    )

    stamp = registry.qualify('robot', 42_000_000)

    assert stamp.stamp_ns == 42_000_000
    assert stamp.source_stamp_ns == 42_000_000
    assert stamp.quality is TimeQuality.LOCAL_QUALIFIED
    assert stamp.uncertainty_ns == 1_000
    assert stamp.domain is ClockDomain.ROBOT


def test_affine_mapping_applies_offset_and_drift_without_promotion():
    registry = _registry()
    registry.register(_affine_spec())

    stamp = registry.qualify('cam0', 10_000_000)

    # offset 1 ms + drift 100 ppm over 10 ms (1 us)
    assert stamp.stamp_ns == 11_001_000
    assert stamp.source_stamp_ns == 10_000_000
    # base 50 us + residual 200 us + drift bound 1 us
    assert stamp.uncertainty_ns == 251_000
    # A mapped clock never becomes local-qualified, however small the residual.
    assert stamp.quality is TimeQuality.AFFINE_MAPPED


def test_affine_mapping_never_promotes_even_with_zero_residual():
    registry = _registry()
    registry.register(
        _affine_spec(
            mapping=_affine_mapping(drift_ppm=0.0, residual_ns=0),
            uncertainty_ns=1_000,
        )
    )

    stamp = registry.qualify('cam0', 10_000_000)

    assert stamp.stamp_ns == 11_000_000
    assert stamp.quality is TimeQuality.AFFINE_MAPPED


def test_mapped_uncertainty_over_budget_is_rejected():
    registry = _registry(max_uncertainty_ns=100_000)
    registry.register(_affine_spec())

    with pytest.raises(TimeQualityError) as exc:
        registry.qualify('cam0', 10_000_000)

    assert exc.value.code == 'UNCERTAINTY_EXCEEDED'


def test_registration_rejects_over_budget_base_uncertainty():
    registry = _registry(max_uncertainty_ns=100_000)

    with pytest.raises(TimeQualityError) as exc:
        registry.register(_affine_spec(uncertainty_ns=200_000))

    assert exc.value.code == 'UNCERTAINTY_EXCEEDED'


def test_registration_rejects_excessive_drift():
    registry = _registry(max_drift_ppm=500.0)

    with pytest.raises(TimeQualityError) as exc:
        registry.register(_affine_spec(mapping=_affine_mapping(drift_ppm=501.0)))

    assert exc.value.code == 'DRIFT_EXCEEDED'


def test_duplicate_clock_registration_is_rejected():
    registry = _registry()
    registry.register(_affine_spec())

    with pytest.raises(TimeQualityError) as exc:
        registry.register(_affine_spec())

    assert exc.value.code == 'CLOCK_ALREADY_REGISTERED'


def test_unknown_clock_is_rejected():
    registry = _registry()

    with pytest.raises(TimeQualityError) as exc:
        registry.qualify('missing', 0)

    assert exc.value.code == 'UNKNOWN_CLOCK'


def test_receipt_only_clock_never_returns_a_capture_stamp():
    registry = _registry(max_uncertainty_ns=50_000_000)
    registry.register(
        ClockSpec(
            clock_id='usb-cam',
            domain=ClockDomain.RECEIPT_ONLY,
            quality=TimeQuality.RECEIPT_ESTIMATED,
            uncertainty_ns=30_000_000,
        )
    )

    with pytest.raises(TimeQualityError) as exc:
        registry.qualify('usb-cam', 1)

    assert exc.value.code == 'NO_CAPTURE_TIME'

    stamp = registry.qualify_receipt('usb-cam', 5_000_000)
    assert stamp.stamp_ns == 5_000_000
    assert stamp.quality is TimeQuality.RECEIPT_ESTIMATED
    assert stamp.uncertainty_ns == 30_000_000


def test_local_clock_cannot_be_qualified_from_receipt_time():
    registry = _registry()
    registry.register(
        ClockSpec(
            clock_id='robot',
            domain=ClockDomain.ROBOT,
            quality=TimeQuality.LOCAL_QUALIFIED,
            uncertainty_ns=1_000,
        )
    )

    with pytest.raises(TimeQualityError) as exc:
        registry.qualify_receipt('robot', 5_000_000)

    assert exc.value.code == 'NOT_RECEIPT_ONLY'


@pytest.mark.parametrize(
    'domain,quality,mapping',
    [
        (ClockDomain.ROBOT, TimeQuality.AFFINE_MAPPED, _affine_mapping()),
        (ClockDomain.EXTERNAL_AFFINE, TimeQuality.AFFINE_MAPPED, None),
        (ClockDomain.ROBOT, TimeQuality.LOCAL_QUALIFIED, _affine_mapping()),
        (ClockDomain.RECEIPT_ONLY, TimeQuality.AFFINE_MAPPED, _affine_mapping()),
    ],
)
def test_invalid_quality_domain_combinations_are_rejected(domain, quality, mapping):
    with pytest.raises(ValueError):
        ClockSpec(
            clock_id='bad',
            domain=domain,
            quality=quality,
            mapping=mapping,
        )


def test_negative_timestamp_is_rejected():
    registry = _registry()
    registry.register(_affine_spec())

    with pytest.raises(TimeQualityError) as exc:
        registry.qualify('cam0', -1)

    assert exc.value.code == 'INVALID_TIMESTAMP'


def test_media_reference_carries_quality_and_source_trace():
    registry = _registry()
    registry.register(_affine_spec())
    qualified = registry.qualify('cam0', 10_000_000)

    reference = MediaReference.from_qualified(
        qualified,
        sensor_id='d435i',
        sequence_id=7,
        receipt_ts_ns=12_000_000,
        sha256='a' * 64,
    )

    assert reference.capture_ts_ns == 11_001_000
    assert reference.source_ts_ns == 10_000_000
    assert reference.receipt_ts_ns == 12_000_000
    assert reference.quality is TimeQuality.AFFINE_MAPPED
    assert reference.uncertainty_ns == 251_000
    view = reference.to_dict()
    assert view['quality'] == 'affine_mapped'
    assert view['quality_code'] == int(TimeQuality.AFFINE_MAPPED)


def test_media_reference_rejects_bad_identity_and_hash():
    with pytest.raises(ValueError):
        MediaReference(
            sensor_id='',
            sequence_id=0,
            capture_ts_ns=0,
            receipt_ts_ns=0,
            quality=TimeQuality.UNKNOWN,
            uncertainty_ns=0,
        )
    with pytest.raises(ValueError):
        MediaReference(
            sensor_id='cam',
            sequence_id=0,
            capture_ts_ns=0,
            receipt_ts_ns=0,
            quality=TimeQuality.UNKNOWN,
            uncertainty_ns=0,
            sha256='ABC',
        )
