"""Unit tests for the alignment / placement-zone / side-view tools.

No camera, no robot: synthetic geometry only. These pin the two ideas that
tonight's real-machine session established - a rigid five-point fit recovers a
known transform, and the side view's coverage metric separates "down" from
"above" using a contour difference, never absolute rows.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import five_point_align as fpa  # noqa: E402
import side_slot_check as ssc  # noqa: E402
import slot_zone as sz  # noqa: E402


def _rect(centre, yaw_deg, length=0.128, width=0.086):
    return fpa._rect_points(np.asarray(centre, float), yaw_deg, length, width)


def test_rigid_fit_recovers_a_known_transform():
    source = _rect((0.20, 0.00), 1.0)
    # move +0.010 m in x, -0.004 m in y, rotate +2 deg
    angle = math.radians(2.0)
    R = np.array([[math.cos(angle), -math.sin(angle)],
                  [math.sin(angle), math.cos(angle)]])
    target = (R @ source.T).T + np.array([0.010, -0.004])
    fitted_R, t = fpa.rigid_fit(source, target)
    assert np.allclose(t, [0.010, -0.004], atol=1e-9)
    assert abs(math.degrees(math.atan2(fitted_R[1, 0], fitted_R[0, 0])) - 2.0) < 1e-6


def test_five_point_fit_reports_the_correction_and_residuals():
    slot = _rect((0.20, 0.00), 1.0, length=0.130, width=0.088)
    tray = _rect((0.2035, -0.0020), 1.2)
    m = fpa.load_seed  # exists, exercised elsewhere
    del m
    tray_o, slot_o = fpa._order(tray), fpa._order(slot)
    R, t = fpa.rigid_fit(tray_o, slot_o)
    # the fit maps the tray ONTO the slot, so the correction is minus the offset
    assert abs(t[0] + 0.0035) < 1e-3 and abs(t[1] - 0.0027) < 1e-3
    residual = np.linalg.norm((R @ tray_o.T).T + t - slot_o, axis=1) * 1000
    # the slot floor is 1 mm larger per side -> ~1.4 mm at the corners
    assert 1.0 < residual.max() < 2.5


def test_slot_zone_inside_outside_and_height_window():
    corners = sz.corners_from_measurement([0.20, 0.0], 0.0, 0.130, 0.088)
    assert sz.inside(corners, 0.0048, 0.1048, 0.20, 0.0, 0.05)[0]
    assert not sz.inside(corners, 0.0048, 0.1048, 0.30, 0.0, 0.05)[0]
    assert not sz.inside(corners, 0.0048, 0.1048, 0.20, 0.0, 0.20)[0]


def test_slot_zone_margin_grows_the_footprint():
    corners = sz.corners_from_measurement([0.20, 0.0], 0.0, 0.130, 0.088)
    grown = sz.expand(corners, 0.005)
    before = np.linalg.norm(corners - corners.mean(axis=0), axis=1)
    after = np.linalg.norm(grown - grown.mean(axis=0), axis=1)
    assert np.allclose(after - before, 0.005, atol=1e-9)


def test_coverage_uses_the_empty_difference():
    empty = {"plate_bbox_px": [100, 300, 500, 380],
             "tops": [300] * 400}
    seated = {"plate_bbox_px": [100, 320, 500, 380],
              "tops": [300] * 80 + [360] * 240 + [300] * 80}
    cov = ssc.coverage(seated, empty)
    assert cov["covered"]
    assert cov["drop_px"] == 60
    assert cov["span_px"] == [180, 419]


def test_coverage_rejects_a_moved_plate():
    empty = {"plate_bbox_px": [100, 300, 500, 380], "tops": [300] * 400}
    moved = {"plate_bbox_px": [140, 300, 540, 380], "tops": [300] * 400}
    with pytest.raises(SystemExit):
        ssc.coverage(moved, empty)


def test_coverage_ignores_an_empty_slot():
    empty = {"plate_bbox_px": [100, 300, 500, 380], "tops": [300] * 400}
    cov = ssc.coverage({"plate_bbox_px": [100, 300, 500, 380],
                        "tops": [300] * 400}, empty)
    assert cov["covered"] is False
