"""Trainer guard tests: weights never land inside the repository."""

import sys

import pytest

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import train_tray_pose  # noqa: E402


def test_refuses_to_write_weights_inside_the_repo():
    with pytest.raises(SystemExit) as raised:
        train_tray_pose.main([
            '--data', str(REPO_ROOT / 'missing.yaml'),
            '--out', str(REPO_ROOT / 'models'),
        ])
    assert 'inside the repo' in str(raised.value)


def test_refuses_a_missing_dataset(tmp_path):
    with pytest.raises(SystemExit) as raised:
        train_tray_pose.main([
            '--data', str(tmp_path / 'missing.yaml'),
            '--out', str(tmp_path / 'run'),
        ])
    assert 'dataset descriptor not found' in str(raised.value)
