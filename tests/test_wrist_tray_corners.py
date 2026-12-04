"""Wrist-view tray corners: the bluish-white grid, not the bright table."""

import sys

import cv2
import numpy as np

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import wrist_tray_corners  # noqa: E402


def _frame(with_tray=True):
    """A wood-coloured table (desaturated) with an optional blue-white tray."""
    image = np.full((480, 640, 3), (150, 175, 185), dtype=np.uint8)  # BGR wood
    if with_tray:
        # 180 x 120 px, the tray's 1.49 aspect
        corners = np.array([[240, 150], [420, 165], [408, 285], [228, 270]],
                           dtype=np.int32)
        cv2.fillPoly(image, [corners], (215, 205, 190))   # bluish white
    return image


def test_finds_the_tray_on_a_bright_table():
    hit = wrist_tray_corners.corners(_frame())
    assert hit is not None
    _, centre, _, sides = hit
    assert 250 <= centre[0] <= 430 and 130 <= centre[1] <= 320
    long_side, short_side = max(sides), min(sides)
    assert long_side / short_side > 1.2


def test_no_tray_is_a_miss_not_the_table():
    assert wrist_tray_corners.corners(_frame(with_tray=False)) is None
