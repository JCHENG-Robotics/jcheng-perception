"""D18 hand-eye qualification gate tests (ROS-free core + loader integration)."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from jcheng_perception_core.handeye_qualification import (
    HandeyeQualificationError,
    qualify,
    require_qualified,
    validate_config,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
WRIST_CONFIG = REPO_ROOT / "config" / "wrist_tf.yaml"


def record() -> dict:
    return {
        "deployable": True,
        "poses_used": [f"p{i:02d}" for i in range(15)],
        "C_consistency": {
            "max_translation_m": 0.00226,
            "max_rotation_deg": 0.49,
        },
        "leave_one_out": {"max_dt_mm": 1.62, "max_dr_deg": 0.15},
        "reprojection_rms_px": {"p01": 0.03, "p02": 0.09},
        "intrinsics": {"qualified": True},
        "clock": {"qualified": True},
        "qualification": {
            "valid": True,
            "evidence_sha256": "sha256:" + "0" * 64,
        },
        "T_flange_cam": {
            "t_m": [0.069953, -0.007049, 0.039750],
            "q_wxyz": [1.0, 0.0, 0.0, 0.0],
        },
    }


def test_qualified_record_passes():
    result = require_qualified(record())
    assert result.valid
    assert result.reasons == ()
    assert result.metrics["valid_poses"] == 15


def test_provisional_record_fails_closed():
    provisional = record()
    provisional["deployable"] = False
    provisional["intrinsics"]["qualified"] = False
    provisional.pop("clock")
    provisional.pop("qualification")
    result = qualify(provisional)
    assert not result.valid
    for reason in (
        "PROVISIONAL",
        "INTRINSICS_UNQUALIFIED",
        "CLOCK_UNQUALIFIED",
        "EVIDENCE_MISSING",
    ):
        assert reason in result.reasons


def test_quality_thresholds():
    cases = [
        ("poses_used", lambda r: r.__setitem__("poses_used", r["poses_used"][:7]), "POSES_INSUFFICIENT"),
        ("c_t", lambda r: r["C_consistency"].__setitem__("max_translation_m", 0.006), "C_TRANSLATION"),
        ("c_r", lambda r: r["C_consistency"].__setitem__("max_rotation_deg", 1.01), "C_ROTATION"),
        ("loo_t", lambda r: r["leave_one_out"].__setitem__("max_dt_mm", 5.01), "LOO_TRANSLATION"),
        ("loo_r", lambda r: r["leave_one_out"].__setitem__("max_dr_deg", 1.01), "LOO_ROTATION"),
        ("reproj", lambda r: r["reprojection_rms_px"].__setitem__("p02", 1.01), "REPROJECTION"),
    ]
    for _, mutate, reason in cases:
        candidate = copy.deepcopy(record())
        mutate(candidate)
        assert reason in qualify(candidate).reasons, reason


def test_invalid_transform():
    candidate = record()
    candidate["T_flange_cam"]["q_wxyz"] = [1.0, 0.0, 0.0, 0.0, 0.0]
    assert "TRANSFORM_INVALID" in qualify(candidate).reasons


def test_legacy_config_without_claim_is_untouched():
    config = {"link4_camera": np.eye(4).tolist()}
    assert validate_config(config) is None


def test_config_claim_requires_all_gates():
    config = {"link4_camera": np.eye(4).tolist(), "valid": True}
    with pytest.raises(HandeyeQualificationError) as ctx:
        validate_config(config)
    assert "POSES_INSUFFICIENT" in ctx.value.reasons
    assert "EVIDENCE_MISSING" in ctx.value.reasons


def test_config_claim_with_full_evidence_passes():
    config = record()
    config["link4_camera"] = np.eye(4).tolist()
    config["valid"] = True
    result = validate_config(config)
    assert result is not None and result.valid


def test_wrist_tf_loader_rejects_unqualified_claim(tmp_path):
    pytest.importorskip("rclpy")
    from jcheng_perception_edge.wrist_tf import _load_config

    data = yaml.safe_load(WRIST_CONFIG.read_text(encoding="utf-8"))
    data["valid"] = True
    path = tmp_path / "wrist_tf.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError) as ctx:
        _load_config(path)
    assert "qualified hand-eye" in str(ctx.value)


def test_wrist_tf_loader_accepts_legacy_config():
    pytest.importorskip("rclpy")
    from jcheng_perception_edge.wrist_tf import _load_config

    config = _load_config(WRIST_CONFIG)
    assert config["camera_frame"] == "camera_optical_measured"
