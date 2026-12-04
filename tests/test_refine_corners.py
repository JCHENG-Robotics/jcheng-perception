"""Synthetic tests for the wrist corner refine (no model, no hardware)."""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "scripts"))

from refine_corners import refine  # noqa: E402


def _rect_image(centre, size, angle_deg, canvas=(480, 640)):
    img = np.full((canvas[0], canvas[1], 3), 180, np.uint8)
    box = cv2.boxPoints((centre, size, angle_deg)).astype(np.int32)
    cv2.fillConvexPoly(img, box, (40, 40, 45))
    img = cv2.GaussianBlur(img, (5, 5), 0)
    return img, box.astype(np.float64)


def _perturb(box, dx, dy, grow):
    c = box.mean(0)
    return c + (box - c) * grow + np.array([dx, dy])


def test_recovers_clean_rectangle():
    for angle in (0.0, 15.0, -25.0, 40.0):
        img, true = _rect_image((320, 240), (300, 200), angle)
        seed = _perturb(true, 6.0, -4.0, 1.08)
        corners, meta = refine(img, seed, band=16)
        assert meta["fallback"] is False, meta
        d = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
        assert abs(max(d) / min(d) - 1.5) < 0.08
        err = max(min(np.linalg.norm(true - c, axis=1)) for c in corners)
        assert err < 4.0, (angle, err)


def test_short_seed_fails_closed():
    img, _ = _rect_image((320, 240), (200, 130), 0.0)
    seed = np.array([[300, 235], [310, 235], [310, 245], [300, 245]], float)
    _corners, meta = refine(img, seed, band=8)
    assert meta["fallback"] is True
