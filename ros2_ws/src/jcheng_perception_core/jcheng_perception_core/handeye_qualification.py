"""Hand-eye qualification gate (D18).

A calibration record may only claim ``valid=true`` / ``deployable=true`` when
the quality, intrinsics, clock and evidence gates pass. The field record from
Ti5 (`calib/handeye_provisional.json`) is explicitly provisional and must fail.

The wrist_tf loader calls :func:`validate_config`; a config without a
``valid``/``deployable`` claim keeps the legacy behavior.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

import numpy as np

from .geometry import quaternion_from_matrix

MIN_VALID_POSES = 8
MAX_C_TRANSLATION_MM = 5.0
MAX_C_ROTATION_DEG = 1.0
MAX_LOO_TRANSLATION_MM = 5.0
MAX_LOO_ROTATION_DEG = 1.0
MAX_REPROJECTION_PX = 1.0
QUATERNION_EPS = 1e-3


class HandeyeQualificationError(ValueError):
    """A hand-eye record cannot be used as a runtime calibration."""

    def __init__(self, reasons: Sequence[str]) -> None:
        self.reasons = tuple(reasons)
        super().__init__("hand-eye not qualified: " + ", ".join(self.reasons))


@dataclass(frozen=True)
class QualificationResult:
    valid: bool
    reasons: tuple[str, ...]
    metrics: Mapping[str, float]


def _max(values: Any) -> float:
    if isinstance(values, Mapping):
        values = values.values()
    if not values:
        return float("nan")
    return max(float(value) for value in values)


def _matrix_transform(matrix: Any) -> dict[str, Any] | None:
    try:
        array = np.asarray(matrix, dtype=np.float64)
        if array.shape != (4, 4):
            return None
        t = [float(value) for value in array[:3, 3]]
        q = [float(value) for value in quaternion_from_matrix(array[:3, :3])]
        return {"t_m": t, "q_wxyz": q}
    except (TypeError, ValueError):
        return None


def qualify(record: Mapping[str, Any]) -> QualificationResult:
    """Evaluate one hand-eye record; never raises for a well-formed mapping."""
    reasons: list[str] = []
    metrics: dict[str, float] = {}

    if not bool(record.get("deployable", False)):
        reasons.append("PROVISIONAL")

    poses = record.get("poses_used") or []
    metrics["valid_poses"] = float(len(poses))
    if len(poses) < MIN_VALID_POSES:
        reasons.append("POSES_INSUFFICIENT")

    transform = record.get("T_flange_cam") or {}
    translation = transform.get("t_m") or []
    quaternion = transform.get("q_wxyz") or []
    try:
        t_ok = len(translation) == 3 and all(
            math.isfinite(float(value)) for value in translation
        )
        q_norm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
        q_ok = len(quaternion) == 4 and abs(q_norm - 1.0) <= QUATERNION_EPS
    except (TypeError, ValueError):
        t_ok = q_ok = False
        q_norm = float("nan")
    metrics["quaternion_norm"] = q_norm
    if not (t_ok and q_ok):
        reasons.append("TRANSFORM_INVALID")

    consistency = record.get("C_consistency") or {}
    c_t = float(consistency.get("max_translation_m", float("nan"))) * 1000.0
    c_r = float(consistency.get("max_rotation_deg", float("nan")))
    metrics["c_t_mm"] = c_t
    metrics["c_r_deg"] = c_r
    if not math.isfinite(c_t) or c_t > MAX_C_TRANSLATION_MM:
        reasons.append("C_TRANSLATION")
    if not math.isfinite(c_r) or c_r > MAX_C_ROTATION_DEG:
        reasons.append("C_ROTATION")

    leave_one_out = record.get("leave_one_out") or {}
    loo_t = float(leave_one_out.get("max_dt_mm", float("nan")))
    loo_r = float(leave_one_out.get("max_dr_deg", float("nan")))
    metrics["loo_t_mm"] = loo_t
    metrics["loo_r_deg"] = loo_r
    if not math.isfinite(loo_t) or loo_t > MAX_LOO_TRANSLATION_MM:
        reasons.append("LOO_TRANSLATION")
    if not math.isfinite(loo_r) or loo_r > MAX_LOO_ROTATION_DEG:
        reasons.append("LOO_ROTATION")

    try:
        reprojection = _max(record.get("reprojection_rms_px") or {})
    except (TypeError, ValueError):
        reprojection = float("nan")
    metrics["reprojection_px"] = reprojection
    if not math.isfinite(reprojection) or reprojection > MAX_REPROJECTION_PX:
        reasons.append("REPROJECTION")

    intrinsics = record.get("intrinsics") or {}
    if not bool(intrinsics.get("qualified", False)):
        reasons.append("INTRINSICS_UNQUALIFIED")

    clock = record.get("clock") or {}
    if not bool(clock.get("qualified", False)):
        reasons.append("CLOCK_UNQUALIFIED")

    evidence = record.get("qualification") or {}
    sha = str(evidence.get("evidence_sha256", ""))
    if not (
        bool(evidence.get("valid", False))
        and sha.startswith("sha256:")
        and len(sha) == 71
    ):
        reasons.append("EVIDENCE_MISSING")

    return QualificationResult(
        valid=not reasons, reasons=tuple(reasons), metrics=metrics
    )


def require_qualified(record: Mapping[str, Any]) -> QualificationResult:
    result = qualify(record)
    if not result.valid:
        raise HandeyeQualificationError(result.reasons)
    return result


def validate_config(config: Mapping[str, Any]) -> QualificationResult | None:
    """Gate a wrist_tf config that claims ``valid``/``deployable``.

    Returns None for legacy configs that make no claim. Raises
    HandeyeQualificationError when a declared claim fails any gate.
    """
    claims = bool(config.get("valid", False)) or bool(
        config.get("deployable", False)
    )
    if not claims:
        return None
    record = {
        "deployable": bool(config.get("deployable", config.get("valid", False))),
        "poses_used": config.get("poses_used") or [],
        "C_consistency": config.get("C_consistency") or {},
        "leave_one_out": config.get("leave_one_out") or {},
        "reprojection_rms_px": config.get("reprojection_rms_px") or {},
        "intrinsics": config.get("intrinsics") or {},
        "clock": config.get("clock") or {},
        "qualification": config.get("qualification") or {},
        "T_flange_cam": config.get("T_flange_cam")
        or _matrix_transform(config.get("link4_camera")),
    }
    return require_qualified(record)
