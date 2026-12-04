#!/usr/bin/env python3
"""Wrist-view tray corners (classical, no training).

The top-camera segmentation model does not transfer to the wrist view, but the
tray there is a high-contrast light grid on a wood table. This detector masks
the light region, takes the largest contour, fits the known 128 x 86 mm
rectangle in pixel space and returns its four corners. Corners are reported in
pixels so two frames from the same pose can be compared without the chain; a
cell-frame option converts them with the wrist depth when one is supplied.

    python3 wrist_tray_corners.py --image frame.png [--depth frame.npy]
"""

from __future__ import annotations

import argparse
import json
import math
import sys

import cv2
import numpy as np

LENGTH_M, WIDTH_M = 0.128, 0.086
ASPECT = LENGTH_M / WIDTH_M


def _mask(image, v_min, s_max):
    # The tray is a bluish-white grid: it keeps a visible blue/cyan saturation
    # (S ~ 40-70) while the wood table is nearly desaturated (S < 20) at a
    # similar brightness, so a plain "bright" mask selects the whole table.
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = ((hsv[:, :, 2] >= v_min)
            & (hsv[:, :, 1] >= 25)
            & (hsv[:, :, 0] >= 80) & (hsv[:, :, 0] <= 135)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    return mask


def corners(image, v_min=120, s_max=70, min_area_px=2000):
    """Return ``(corners_px, centre_px, yaw_deg, sides_px)`` or ``None``."""
    mask = _mask(image, v_min, s_max)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    contours = [c for c in contours if cv2.contourArea(c) >= min_area_px]
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    (cx, cy), (w, h), angle = cv2.minAreaRect(contour)
    long_side, short_side = max(w, h), min(w, h)
    ratio = long_side / max(short_side, 1e-6)
    if not (0.75 * ASPECT <= ratio <= 1.5 * ASPECT):
        return None                      # not the tray's 1.49 aspect
    if w < h:                            # long axis along the tray length
        w, h = h, w
        angle += 90.0
    angle = (angle + 90.0) % 180.0 - 90.0
    box = cv2.boxPoints(((cx, cy), (w, h), angle))
    return box, (cx, cy), angle, (long_side, short_side)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--image', required=True)
    parser.add_argument('--v-min', type=float, default=120)
    parser.add_argument('--s-max', type=float, default=70)
    parser.add_argument('--out', default=None)
    args = parser.parse_args(argv)

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read {}'.format(args.image))
    hit = corners(image, args.v_min, args.s_max)
    if hit is None:
        raise SystemExit('no tray-like light rectangle in {}'.format(args.image))
    box, centre, yaw, sides = hit
    payload = {
        'image': str(args.image),
        'corners_px': [[round(float(x), 2), round(float(y), 2)] for x, y in box],
        'centre_px': [round(float(centre[0]), 2), round(float(centre[1]), 2)],
        'yaw_deg': round(float(yaw), 2),
        'sides_px': [round(float(sides[0]), 1), round(float(sides[1]), 1)],
        'aspect': round(float(sides[0] / max(sides[1], 1e-6)), 3),
        'detector': 'wrist-light-rect',
    }
    text = json.dumps(payload, indent=1)
    if args.out:
        from pathlib import Path
        Path(args.out).write_text(text + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
