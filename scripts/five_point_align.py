#!/usr/bin/env python3
"""Five-point alignment: the tray's 4 corners + centre against the slot's.

Both shapes are taken in the cell frame and reduced to a rigid 2-D transform,
so the output is the correction the TCP needs::

    tray_centre -> slot_centre   (dx, dy in mm)
    tray yaw    -> slot yaw      (dyaw in degrees)

Correspondence is by nearest point after sorting both quads by angle, so it
does not depend on how the polygon was drawn. Per-point residuals are reported:
they are the check that the two rectangles really are the same size (the slot's
floor is 1 mm larger per side, so ~1 mm residuals are expected and harmless).

Sources (any mix):

* ``--tray-labelme`` / ``--slot-labelme`` - labelme JSON with a 4-point polygon
  and a centre point (``tray`` + ``tray_center`` or ``slot`` + ``slot_center``);
* ``--tray-seed`` / ``--slot-seed`` - a JSON with ``center_m`` and ``yaw_deg``
  plus the known size (``--tray-size-mm`` / ``--slot-size-mm``).

    python3 five_point_align.py --tray-seed runs/f30.pose.seed.json \
        --slot-labelme labelme_slot_20261205/slot1.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import labelme_to_target as lt  # noqa: E402


def _shape_from_corners(corners, centre=None):
    corners = np.asarray(corners, dtype=float)
    centre = corners.mean(axis=0) if centre is None else np.asarray(centre, float)
    return np.vstack([corners, centre])


def _rect_points(centre_m, yaw_deg, length_m, width_m):
    cosine, sine = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    out = []
    for u, v in ((-length_m / 2, -width_m / 2), (length_m / 2, -width_m / 2),
                 (length_m / 2, width_m / 2), (-length_m / 2, width_m / 2)):
        out.append([centre_m[0] + u * cosine - v * sine,
                    centre_m[1] + u * sine + v * cosine])
    return _shape_from_corners(out, centre_m)


def load_labelme(path, polygon_label, centre_label, height_m):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    quads = lt.shapes_of(payload, polygon_label)
    if not quads:
        raise SystemExit(f"{path}: no {polygon_label!r} polygon")
    corners = lt.cell_points(quads[0], height_m)
    centres = lt.point_shapes_of(payload, centre_label)
    centre = (lt.cell_points(np.asarray([centres[0]]), height_m)[0]
              if centres else None)
    return _shape_from_corners(corners, centre)


def load_seed(path, size_mm):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    return _rect_points(np.asarray(payload["center_m"][:2], float),
                        float(payload["yaw_deg"]),
                        size_mm[0] / 1000.0, size_mm[1] / 1000.0)


def _order(shape):
    """Corners sorted CCW about the centre, centre last."""
    corners, centre = shape[:4], shape[4]
    order = np.argsort(np.arctan2(corners[:, 1] - centre[1],
                                  corners[:, 0] - centre[0]))
    return np.vstack([corners[order], centre])


def rigid_fit(moving, target):
    """Least-squares rotation+translation taking ``moving`` onto ``target``."""
    mc, tc = moving.mean(axis=0), target.mean(axis=0)
    H = (moving - mc).T @ (target - tc)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, d])
    R = Vt.T @ D @ U.T
    t = tc - R @ mc
    return R, t


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tray-labelme")
    ap.add_argument("--tray-seed")
    ap.add_argument("--slot-labelme")
    ap.add_argument("--slot-seed")
    ap.add_argument("--tray-size-mm", nargs=2, type=float, default=(128.0, 86.0))
    ap.add_argument("--slot-size-mm", nargs=2, type=float, default=(130.0, 88.0))
    ap.add_argument("--tray-height", type=float, default=0.017)
    ap.add_argument("--slot-height", type=float, default=0.0048)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    if args.tray_labelme:
        tray = load_labelme(args.tray_labelme, "tray", "tray_center",
                            args.tray_height)
    elif args.tray_seed:
        tray = load_seed(args.tray_seed, args.tray_size_mm)
    else:
        ap.error("give --tray-labelme or --tray-seed")
    if args.slot_labelme:
        slot = load_labelme(args.slot_labelme, "slot", "slot_center",
                            args.slot_height)
    elif args.slot_seed:
        slot = load_seed(args.slot_seed, args.slot_size_mm)
    else:
        ap.error("give --slot-labelme or --slot-seed")

    tray, slot = _order(tray), _order(slot)
    # nearest-corner correspondence: match tray corners to slot corners by the
    # cyclic shift that minimises the sum of distances
    best = None
    for shift in range(4):
        perm = np.concatenate([np.roll(slot[:4], shift, axis=0), slot[4:]])
        cost = float(np.sum(np.linalg.norm(tray - perm, axis=1)))
        if best is None or cost < best[0]:
            best = (cost, perm)
    target = best[1]

    R, t = rigid_fit(tray, target)
    moved = (R @ tray.T).T + t
    residual = np.linalg.norm(moved - target, axis=1) * 1000.0
    dx, dy = float(t[0]) * 1000.0, float(t[1]) * 1000.0
    dyaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    dyaw = (dyaw + 180.0) % 360.0 - 180.0
    match_cost_mm = best[0] / 5.0 * 1000.0

    out = {
        "schema": "jcheng.cell.five_point_align.v1",
        "dx_mm": dx, "dy_mm": dy, "dyaw_deg": dyaw,
        "residual_mm": [float(v) for v in residual],
        "residual_max_mm": float(residual.max()),
        "tray_points_m": tray.tolist(),
        "slot_points_m": target.tolist(),
        "match_cost_mm": match_cost_mm,
    }
    if args.json:
        print(json.dumps(out, indent=1))
        return 0

    print(f"tray   {np.array2string(tray, precision=4)}")
    print(f"slot   {np.array2string(target, precision=4)}")
    print(f"correction  dx={dx:+.2f} mm  dy={dy:+.2f} mm  dyaw={dyaw:+.2f} deg")
    print(f"residual    per point {[round(float(v), 2) for v in residual]} mm "
          f"(max {out['residual_max_mm']:.2f})")
    print(f"shape check mean corner distance before fit {match_cost_mm:.2f} mm "
          f"(slot floor is ~1 mm larger per side)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
