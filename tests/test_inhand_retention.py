"""Synthetic ArUco acquisition tests for the in-hand retention helper.

The images are generated markers, not real camera frames. The test proves the
acquisition + classifier wiring and the failure paths; it does not measure real
slip detection.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, "detectMarkers") or not hasattr(cv2.aruco, "drawMarker"):
    pytest.skip("cv2.aruco detectMarkers/drawMarker is unavailable (opencv-contrib required)", allow_module_level=True)

ROOT = Path(__file__).resolve().parents[1]
_SPEC = importlib.util.spec_from_file_location("inhand_retention", ROOT / "scripts" / "inhand_retention.py")
_MODULE = importlib.util.module_from_spec(_SPEC)
assert _SPEC.loader is not None
_SPEC.loader.exec_module(_MODULE)
detect_marker = _MODULE.detect_marker
frames_from_images = _MODULE.frames_from_images
main = _MODULE.main

DICT = cv2.aruco.DICT_4X4_50
TAG_ID = 7
SIZE = 200


def _write_marker(path, offset_x: int | None) -> None:
    canvas = np.full((480, 640), 255, np.uint8)
    if offset_x is not None:
        marker = cv2.aruco.drawMarker(cv2.aruco.getPredefinedDictionary(DICT), TAG_ID, SIZE)
        canvas[100:100 + SIZE, 100 + offset_x:100 + offset_x + SIZE] = marker
    cv2.imwrite(str(path), canvas)


def _sequence(tmp_path, offsets):
    paths = []
    for index, offset in enumerate(offsets):
        path = tmp_path / f"frame_{index:02d}.png"
        _write_marker(path, offset)
        paths.append(path)
    return paths


def test_detect_marker_finds_the_generated_tag(tmp_path) -> None:
    path = _sequence(tmp_path, [0])[0]
    detection = detect_marker(path, TAG_ID)
    assert detection["found"] is True
    assert detection["tag_id"] == TAG_ID
    assert 100 <= detection["centre_px"][0] <= 300


def test_detect_marker_reports_a_missing_tag(tmp_path) -> None:
    path = _sequence(tmp_path, [None])[0]
    detection = detect_marker(path, TAG_ID)
    assert detection["found"] is False
    assert detection["error"] == "no tag"


def test_stable_tag_is_held(tmp_path) -> None:
    frames, reference = frames_from_images(
        _sequence(tmp_path, [0, 0, 0, 0, 0]), TAG_ID, px_per_mm=2.65
    )
    assert reference is not None
    from jcheng_perception_core.retention import observe

    result = observe(frames)
    assert result.state == "HELD"
    assert result.positive_frames == 5


def test_shifted_tag_is_slipping(tmp_path) -> None:
    frames, _ = frames_from_images(
        _sequence(tmp_path, [0, 40, 80, 120, 160]), TAG_ID, px_per_mm=2.65
    )
    from jcheng_perception_core.retention import RetentionConfig, observe

    result = observe(frames, RetentionConfig(slip_threshold_m=0.003))
    assert result.state == "SLIPPING"
    assert result.shift_m > 0.003


def test_one_missing_frame_is_not_a_drop(tmp_path) -> None:
    frames, _ = frames_from_images(
        _sequence(tmp_path, [0, 0, None, 0, 0]), TAG_ID, px_per_mm=2.65
    )
    from jcheng_perception_core.retention import observe

    result = observe(frames)
    assert result.state != "NOT_HELD"


def test_all_missing_frames_are_occluded(tmp_path) -> None:
    frames, _ = frames_from_images(
        _sequence(tmp_path, [None, None, None, None, None]), TAG_ID, px_per_mm=2.65
    )
    from jcheng_perception_core.retention import observe

    result = observe(frames)
    assert result.state == "OCCLUDED"


def test_cli_reports_a_held_synthetic_window(tmp_path, capsys) -> None:
    paths = _sequence(tmp_path, [0, 0, 0, 0, 0])
    code = main(
        [
            "--images",
            *[str(path) for path in paths],
            "--tag-id",
            str(TAG_ID),
            "--px-per-mm",
            "2.65",
            "--json",
        ]
    )
    assert code == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["state"] == "HELD"
    assert "not a general object-retention" in payload["note"]
