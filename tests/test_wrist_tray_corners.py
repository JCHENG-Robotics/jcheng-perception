"""Synthetic tests for the wrist tray corner detector (classical, no model)."""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "scripts"))

import wrist_tray_corners as wtc  # noqa: E402


def _hsv_bgr(h, s, v):
    bgr = cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0]
    return tuple(int(x) for x in bgr)


def _scene(centre, size, angle_deg, canvas=(480, 640)):
    img = np.full((canvas[0], canvas[1], 3), _hsv_bgr(20, 40, 160), np.uint8)
    box = cv2.boxPoints((centre, size, angle_deg)).astype(np.int32)
    cv2.fillConvexPoly(img, box, _hsv_bgr(110, 60, 220))
    return img


def test_detects_known_rectangle():
    img = _scene((320, 240), (300, 200), 25.0)
    hit = wtc.corners(img)
    assert hit is not None
    _box, centre, _yaw, sides = hit
    long_side, short_side = max(sides), min(sides)
    assert abs(long_side / short_side - 1.5) < 0.15
    assert abs(centre[0] - 320) < 12 and abs(centre[1] - 240) < 12


def test_blank_image_returns_none():
    img = np.full((480, 640, 3), _hsv_bgr(20, 40, 160), np.uint8)
    assert wtc.corners(img) is None
