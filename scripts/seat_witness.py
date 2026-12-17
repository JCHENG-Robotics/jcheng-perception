#!/usr/bin/env python3
"""Offline seat-witness report for SCEN-01 fixed-cell transfer (E04).

This is an offline report builder and schema check. It reads synthetic or
recorded observation JSON and emits a ``jcheng.perception.seat_witness.v1``
record. It never opens a camera, robot or DDS topic and never commands motion.

A witness record carries, per plan E04:
  trial_id, captured_at, clock_source, reference_frame, calibration_sha256,
  raw_frames (or measurement refs), measurements, errors and verdict.

Verdicts:
  seated                 release and retreat both within frozen tolerances
  edge_only              part rests only on the fixture edge
  lateral_aligned_not_vertical
                         lateral error inside tolerance but vertical not seated
  slipped_after_release  post-release or post-retreat displacement out of tolerance
  unknown                missing side view, missing calibration or tolerances,
                         or conflicting observations; never counted as success

Tolerances are site/QA frozen values (E09). When they are absent the verdict is
``unknown`` rather than a guessed pass.
"""

from __future__ import annotations

import argparse
import json
import sys

SCHEMA = "jcheng.perception.seat_witness.v1"
VERDICTS = (
    "seated",
    "edge_only",
    "lateral_aligned_not_vertical",
    "slipped_after_release",
    "unknown",
)
REQUIRED_TOLERANCE_KEYS = ("lateral_mm", "vertical_mm")


def _abs_measure(observation, key):
    value = observation.get(key)
    return None if value is None else abs(float(value))


def evaluate(observation: dict, tolerances: dict | None = None) -> dict:
    """Return a witness report for one trial observation.

    ``observation`` keys:
      trial_id, captured_at, clock_source, reference_frame,
      calibration_sha256, raw_frames, side_view_present,
      after_release {lateral_mm, vertical_mm, support, tilt_deg},
      after_retreat {lateral_mm, vertical_mm, support, tilt_deg},
      conflicting (optional bool), errors (optional list[str])
    """

    errors = list(observation.get("errors") or [])
    verdict = "unknown"
    reasons: list[str] = []

    if not observation.get("trial_id"):
        errors.append("missing_trial_id")
    if not observation.get("captured_at"):
        errors.append("missing_captured_at")
    if not observation.get("clock_source"):
        errors.append("missing_clock_source")
    if not observation.get("reference_frame"):
        errors.append("missing_reference_frame")
    if not observation.get("calibration_sha256"):
        errors.append("missing_calibration_hash")
    if not observation.get("raw_frames"):
        errors.append("missing_raw_frames")

    if observation.get("conflicting"):
        errors.append("conflicting_observations")
    if observation.get("side_view_present") is not True:
        errors.append("missing_side_view")

    tolerances = tolerances or {}
    lat_tol = tolerances.get("lateral_mm")
    vert_tol = tolerances.get("vertical_mm")
    if lat_tol is None or vert_tol is None:
        errors.append("tolerances_not_frozen")

    release = observation.get("after_release") or {}
    retreat = observation.get("after_retreat") or {}
    lat_rel = _abs_measure(release, "lateral_mm")
    vert_rel = _abs_measure(release, "vertical_mm")
    lat_ret = _abs_measure(retreat, "lateral_mm")
    vert_ret = _abs_measure(retreat, "vertical_mm")
    if lat_rel is None or vert_rel is None or lat_ret is None or vert_ret is None:
        errors.append("missing_measurement")
    if release.get("support") not in {"fixture_floor", "fixture_edge", "none", None}:
        errors.append("unknown_support")
    if retreat.get("support") not in {"fixture_floor", "fixture_edge", "none", None}:
        errors.append("unknown_support")

    decide = None
    if not errors and lat_tol is not None and vert_tol is not None:
        if release.get("support") == "fixture_edge" or retreat.get("support") == "fixture_edge":
            decide = "edge_only"
        elif release.get("slipped") is True or retreat.get("slipped") is True:
            decide = "slipped_after_release"
        elif lat_ret > lat_tol or vert_ret > vert_tol:
            # displacement after release/retreat beyond tolerance
            decide = "slipped_after_release"
        elif lat_rel <= lat_tol and vert_rel > vert_tol:
            decide = "lateral_aligned_not_vertical"
        elif lat_rel <= lat_tol and vert_rel <= vert_tol:
            decide = "seated"
        else:
            decide = "unknown"
            reasons.append("no_rule_matched")

    if decide is None:
        verdict = "unknown"
    else:
        verdict = decide

    return {
        "schema": SCHEMA,
        "trial_id": observation.get("trial_id"),
        "captured_at": observation.get("captured_at"),
        "clock_source": observation.get("clock_source"),
        "reference_frame": observation.get("reference_frame"),
        "calibration_sha256": observation.get("calibration_sha256"),
        "raw_frames": list(observation.get("raw_frames") or []),
        "side_view_present": observation.get("side_view_present") is True,
        "after_release": release,
        "after_retreat": retreat,
        "tolerances_used": {"lateral_mm": lat_tol, "vertical_mm": vert_tol},
        "errors": errors,
        "reasons": reasons,
        "verdict": verdict,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observation", required=True, help="observation JSON path")
    parser.add_argument("--tolerances", help="tolerance JSON path (site/QA frozen)")
    parser.add_argument("--out", help="write the witness report JSON here")
    args = parser.parse_args(argv)

    observation = json.load(open(args.observation, encoding="utf-8"))
    tolerances = json.load(open(args.tolerances, encoding="utf-8")) if args.tolerances else None
    report = evaluate(observation, tolerances)
    text = json.dumps(report, indent=2, sort_keys=True)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
    else:
        print(text)
    return 0 if report["verdict"] != "unknown" else 2


if __name__ == "__main__":
    sys.exit(main())
