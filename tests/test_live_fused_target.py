"""Tests for the live dual-camera target script's pose tracking."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from jcheng_perception_core.cell_frame import load_cell_frame

ROOT = Path(__file__).resolve().parents[1]
JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def _load_script():
    spec = importlib.util.spec_from_file_location(
        "live_fused_target", ROOT / "scripts" / "live_fused_target.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _FakeChain:
    joints = JOINTS


class _FakeKinematics:
    """A base-link x translation is enough to expose a stale extrinsic."""

    def forward(self, chain, values):
        transform = np.eye(4)
        transform[0, 3] = float(values[0])
        return transform


def _args():
    return SimpleNamespace(
        wrist_tool="wrist_camera_left",
        top_frame="camera_color_optical_frame",
    )


def test_camera_pose_tracks_the_measured_joints() -> None:
    module = _load_script()
    registry = load_cell_frame(ROOT / "config" / "cell_piper_x.yaml")
    first = module._camera_pose(
        _args(), _FakeKinematics(), _FakeChain(), registry, None,
        (list(JOINTS), [0.0] * 6))
    second = module._camera_pose(
        _args(), _FakeKinematics(), _FakeChain(), registry, None,
        (list(JOINTS), [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]))
    moved = float(np.linalg.norm(second[1][:3, 3] - first[1][:3, 3]))
    assert abs(moved - 0.1) < 1e-6
    # The top view is static and must not move with the arm.
    assert np.allclose(first[0], second[0])


def test_camera_pose_rejects_a_joint_order_mismatch() -> None:
    module = _load_script()
    registry = load_cell_frame(ROOT / "config" / "cell_piper_x.yaml")
    with pytest.raises(SystemExit, match="joint order"):
        module._camera_pose(
            _args(), _FakeKinematics(), _FakeChain(), registry, None,
            (list(JOINTS)[:5], [0.0] * 5))
