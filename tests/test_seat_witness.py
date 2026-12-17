"""Seat-witness report semantics over synthetic fixtures (E04)."""

import json
import sys
from pathlib import Path

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import seat_witness  # noqa: E402

FIXTURES = REPO_ROOT / 'tests' / 'fixtures' / 'seat_witness'
TOLERANCES = json.loads((FIXTURES / 'tolerances.json').read_text())


def _report(name):
    obs = json.loads((FIXTURES / name).read_text())
    return seat_witness.evaluate(obs, TOLERANCES)


def test_seated_positive():
    report = _report('seated.json')
    assert report['verdict'] == 'seated'
    assert report['errors'] == []
    assert report['trial_id'] == 'trial-001'
    assert report['calibration_sha256'].startswith('sha256:')
    assert report['raw_frames']


def test_edge_only_counterexample():
    assert _report('edge_only.json')['verdict'] == 'edge_only'


def test_lateral_aligned_but_not_vertically_seated():
    assert _report('lateral_aligned_not_vertical.json')['verdict'] == (
        'lateral_aligned_not_vertical'
    )


def test_slipped_after_release_counterexample():
    assert _report('slipped_after_release.json')['verdict'] == 'slipped_after_release'


def test_missing_side_view_is_unknown_not_success():
    report = _report('unknown_missing_side_view.json')
    assert report['verdict'] == 'unknown'
    assert 'missing_side_view' in report['errors']


def test_conflicting_observations_are_unknown():
    report = _report('unknown_conflict.json')
    assert report['verdict'] == 'unknown'
    assert 'conflicting_observations' in report['errors']


def test_unfrozen_tolerances_yield_unknown():
    obs = json.loads((FIXTURES / 'seated.json').read_text())
    report = seat_witness.evaluate(obs, None)
    assert report['verdict'] == 'unknown'
    assert 'tolerances_not_frozen' in report['errors']


def test_missing_calibration_hash_is_unknown():
    obs = json.loads((FIXTURES / 'seated.json').read_text())
    obs['calibration_sha256'] = None
    report = seat_witness.evaluate(obs, TOLERANCES)
    assert report['verdict'] == 'unknown'
    assert 'missing_calibration_hash' in report['errors']
