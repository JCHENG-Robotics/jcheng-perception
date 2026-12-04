#!/usr/bin/env python3
"""Refine a seed quadrilateral to the true outer edges (YOLO seed + edge fit).

The segmentation model locates the object but its mask is a coarse blob (the
aspect comes out ~1.2-1.35 instead of the true 1.49). This module takes the
seed corners (from ``minAreaRect`` of the mask) and snaps each of the four
sides onto the strongest image gradient found along the side normal, then fits
four lines and intersects them. It fail-safe returns the seed if the fit is not
plausible.

    python3 refine_corners.py --image f.jpg --seed seed.json [--out out.json]
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np


def _order(corners):
    c = np.asarray(corners, dtype=np.float64)
    centre = c.mean(0)
    ang = np.arctan2(c[:, 1] - centre[1], c[:, 0] - centre[0])
    return c[np.argsort(ang)]


def _grad(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    return cv2.magnitude(gx, gy)


def _fit_line(points):
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
    if len(points) < 6:
        return None
    return cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).reshape(-1)


def _intersect(l1, l2):
    vx1, vy1, x1, y1 = l1
    vx2, vy2, x2, y2 = l2
    det = vx1 * (-vy2) - vy1 * (-vx2)
    if abs(det) < 1e-8:
        return None
    # x1 + t vx1 = x2 + s vx2 ; y1 + t vy1 = y2 + s vy2
    dx, dy = x2 - x1, y2 - y1
    t = (dx * (-vy2) - dy * (-vx2)) / det
    return np.array([x1 + t * vx1, y1 + t * vy1], dtype=np.float64)


def _plausible(corners):
    d = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    d = d[d > 1e-6]
    if len(d) != 4:
        return False
    long_side, short_side = max(d), min(d)
    if short_side < 20:
        return False
    return 1.15 <= long_side / short_side <= 2.0


def refine(image, seed_corners, band=18, samples=48, grad_min=8.0):
    """Snap each seed side onto the strongest nearby gradient; return corners.

    Returns ``(corners_px, meta)``; falls back to the seed when the fit is not
    plausible (``meta['fallback']`` is True).
    """
    g = _grad(image)
    h, w = g.shape
    seed = _order(seed_corners)
    lines, side_stats = [], []
    for i in range(4):
        p0 = seed[i]
        p1 = seed[(i + 1) % 4]
        seg = p1 - p0
        length = float(np.linalg.norm(seg))
        if length < 10:
            return seed, {"fallback": True, "reason": "short seed side"}
        u = seg / length
        n = np.array([-u[1], u[0]])
        pts = []
        for k in range(samples):
            t = 0.08 + 0.84 * k / max(1, samples - 1)
            base = p0 + seg * t
            best_v, best_off = -1.0, 0.0
            for off in range(-band, band + 1):
                px = base + n * off
                ix, iy = int(round(px[0])), int(round(px[1]))
                if ix < 1 or iy < 1 or ix >= w - 1 or iy >= h - 1:
                    continue
                v = float(g[iy, ix])
                if v > best_v:
                    best_v, best_off = v, off
            if best_v >= grad_min:
                pts.append(base + n * best_off)
        line = _fit_line(pts) if len(pts) >= 8 else None
        if line is None:
            line = np.array([u[0], u[1], p0[0], p0[1]], dtype=np.float64)
            side_stats.append({"side": i, "points": len(pts), "seed_line": True})
        else:
            side_stats.append({"side": i, "points": len(pts), "seed_line": False})
        lines.append(line)

    corners = []
    for i in range(4):
        c = _intersect(lines[i], lines[(i + 1) % 4])
        if c is None:
            return seed, {"fallback": True, "reason": "parallel lines",
                          "sides": side_stats}
        corners.append(c)
    corners = np.asarray(corners)
    if not _plausible(corners):
        return seed, {"fallback": True, "reason": "implausible aspect",
                      "sides": side_stats, "candidate": corners.tolist()}
    # keep corners in the seed's rotational order, starting near seed[0]
    corners = _order(corners)
    start = int(np.argmin(np.linalg.norm(corners - seed[0], axis=1)))
    corners = np.roll(corners, -start, axis=0)
    d = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
    return corners, {"fallback": False, "sides": side_stats,
                     "sides_px": [round(float(v), 1) for v in d],
                     "aspect": round(float(max(d) / min(d)), 3)}


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    parser.add_argument("--seed", required=True, help="JSON with corners_px")
    parser.add_argument("--out", default=None)
    parser.add_argument("--band", type=int, default=18)
    args = parser.parse_args(argv)
    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit("cannot read {}".format(args.image))
    seed = json.loads(Path(args.seed).read_text())["corners_px"]
    corners, meta = refine(image, seed, band=args.band)
    payload = {"image": str(args.image),
               "corners_px": [[round(float(x), 2), round(float(y), 2)]
                              for x, y in corners],
               "refine": meta}
    text = json.dumps(payload, indent=1)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
