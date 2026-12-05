"""Unit tests for the top-camera geometry and the labelme pose exporters.

These do not touch a camera or the Orin: they pin the projection round trip
(the one thing every downstream number depends on) and the label formatting.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import labelme_to_target as lt  # noqa: E402
import labelme_to_yolo_pose as pose  # noqa: E402
import top_camera as tc  # noqa: E402


@pytest.mark.parametrize("height_m", [0.0048, 0.017, 0.044])
@pytest.mark.parametrize("x,y", [(0.20, 0.0), (0.29, 0.13), (0.10, -0.20)])
def test_projection_round_trip(height_m, x, y):
    """pixel -> cell -> pixel comes back within 0.05 px at three planes."""
    u, v = tc.cell_to_pixel(x, y, height_m)
    point = lt.cell_points(np.asarray([[u, v]]), height_m)[0]
    assert np.linalg.norm(point - [x, y]) < 5e-5      # 0.05 mm


def test_height_changes_the_implied_position():
    """The same pixel means different cell points on different planes.

    2026-12-05: a 4 cm plane error is worth tens of millimetres laterally, so
    every shape must be projected at its own height.
    """
    u, v = tc.cell_to_pixel(0.24, 0.13, 0.044)
    low = lt.cell_points(np.asarray([[u, v]]), 0.0048)[0]
    high = lt.cell_points(np.asarray([[u, v]]), 0.044)[0]
    assert np.linalg.norm(low - high) * 1000.0 > 20.0


def test_rectangle_from_quad_recovers_pose():
    centre = (0.22, 0.05)
    yaw_deg = 4.0
    cosine, sine = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    corners = []
    for a, b in ((-0.064, -0.043), (0.064, -0.043),
                 (0.064, 0.043), (-0.064, 0.043)):
        corners.append([centre[0] + a * cosine - b * sine,
                        centre[1] + a * sine + b * cosine])
    quad = np.asarray([tc.cell_to_pixel(*c, 0.044) for c in corners])
    _, rec_centre, rec_yaw, _, sizes = lt.rectangle_from_quad(quad, 0.044)
    assert np.linalg.norm(rec_centre - centre) < 1e-4
    assert abs(((rec_yaw - yaw_deg + 90) % 180) - 90) < 0.05
    assert abs(sizes[0] - 0.128) < 1e-4 and abs(sizes[1] - 0.086) < 1e-4


def test_grasp_pair_ordering_is_pose_independent():
    """The +cell-y grasp point is always index 1, whatever the drawing order."""
    centre = np.array([320.0, 240.0])
    a = np.array([320.0, 260.0])
    b = np.array([320.0, 220.0])
    first = pose._order_grasp_pair(centre, [a, b], 0.044)
    second = pose._order_grasp_pair(centre, [b, a], 0.044)
    assert np.allclose(first[0], second[0]) and np.allclose(first[1], second[1])


def test_yolo_line_format():
    line = pose.to_line(np.asarray([100.0, 100.0, 200.0, 180.0]),
                        np.asarray([[150.0, 140.0], [190.0, 140.0],
                                    [110.0, 140.0]]), 640, 480)
    fields = line.split()
    assert fields[0] == "0" and len(fields) == 5 + 3 * 3
    assert abs(float(fields[1]) - 150.0 / 640) < 1e-6
    assert [float(v) for v in fields[5::3]][:3] == [150.0 / 640, 190.0 / 640,
                                                    110.0 / 640]
    assert all(float(v) == 2.0 for v in fields[7::3])


def test_heads_declare_flip_index_consistently():
    for head in pose.HEADS.values():
        assert len(head["flip_idx"]) == len(head["names"])
        assert sorted(head["flip_idx"]) == list(range(len(head["names"])))
