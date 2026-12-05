#!/usr/bin/env python3
"""Placement zone: the slot pocket extruded upward into a prism.

Two ways to define the footprint:

* ``--labelme top_slot.json`` - a hand annotation (``slot`` 4-point polygon +
  ``slot_center`` point), converted pixel -> cell with the same top-camera
  calibration the rest of the chain uses. Use this for a one-off calibration.
* ``--slot-json place_slot_*.json`` - an existing
  ``jcheng.cell_target.slot_measurement.v1`` payload (slot_target.py output).

The zone is the footprint swept from ``--z-min`` (default: the slot rim) up to
``--z-max``. The design intent is "as soon as the held tray is anywhere above
the slot, start aligning", so ``--z-max`` is generous; note that the arm cannot
reach 1.0 m, so a large ``z-max`` only makes the gate permissive, it does not
extend where the tray can physically be.

    python3 slot_zone.py --slot-json place_slot_20261201.json --z-max 1.0 \
        --out runs_20261205/zone.json
    python3 slot_zone.py --zone runs_20261205/zone.json --check 0.21 0.01 0.25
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

SCHEMA = "jcheng.cell.placement_zone.v1"


def corners_from_measurement(center_m, yaw_deg, length_m, width_m):
    cosine, sine = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    half_l, half_w = length_m / 2.0, width_m / 2.0
    out = []
    for u, v in ((-half_l, -half_w), (-half_l, half_w),
                 (half_l, half_w), (half_l, -half_w)):
        out.append([center_m[0] + u * cosine - v * sine,
                    center_m[1] + u * sine + v * cosine])
    return np.asarray(out)


def expand(corners, margin_m):
    """Grow the quad about its centre (a margin, not a true offset polygon)."""
    if margin_m <= 0.0:
        return corners
    centre = corners.mean(axis=0)
    directions = corners - centre
    norms = np.linalg.norm(directions, axis=1, keepdims=True)
    scale = (norms + margin_m) / norms
    return centre + directions * scale


def inside(corners, z_min, z_max, x, y, z):
    """Convex-CCW point test plus the z window."""
    if not (z_min <= z <= z_max):
        return False, "z outside [%.4f, %.4f]" % (z_min, z_max)
    centre = corners.mean(axis=0)
    order = np.argsort(np.arctan2(corners[:, 1] - centre[1],
                                  corners[:, 0] - centre[0]))
    quad = corners[order]
    for i in range(len(quad)):
        a, b = quad[i], quad[(i + 1) % len(quad)]
        cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
        if cross < 0.0:
            return False, "outside the footprint"
    return True, "inside"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--labelme", help="labelme JSON with slot + slot_center")
    ap.add_argument("--slot-json", help="slot_measurement.v1 payload")
    ap.add_argument("--height", type=float, default=0.044,
                    help="plane used for the labelme pixel -> cell mapping, m")
    ap.add_argument("--z-min", type=float, default=None)
    ap.add_argument("--z-max", type=float, default=None,
                    help="top of the gate; default z_min + --rise-mm")
    ap.add_argument("--rise-mm", type=float, default=100.0,
                    help="gate height above the slot rim (owner 2026-12-05: "
                         "100 mm)")
    ap.add_argument("--side-trigger-mm", type=float, default=25.0,
                    help="remaining gap at which the side camera joins "
                         "(owner 2026-12-05: 25 mm)")
    ap.add_argument("--margin-mm", type=float, default=0.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--zone", help="existing zone JSON, for --check")
    ap.add_argument("--check", nargs=3, type=float, metavar=("X", "Y", "Z"))
    args = ap.parse_args(argv)

    if args.check:
        zone_path = Path(args.zone).resolve() if args.zone else None
        if zone_path is None:
            ap.error("--check needs --zone")
        zone = json.loads(zone_path.read_text(encoding="utf-8"))
        ok, why = inside(np.asarray(zone["corners_m"]), zone["z_min"],
                         zone["z_max"], *args.check)
        print(f"{'INSIDE ' if ok else 'OUTSIDE'} {why}")
        return 0 if ok else 3

    if not args.labelme and not args.slot_json:
        ap.error("give --labelme or --slot-json")

    if args.labelme:
        payload = json.loads(Path(args.labelme).read_text(encoding="utf-8"))
        quads = lt.shapes_of(payload, "slot")
        centres = lt.point_shapes_of(payload, "slot_center")
        if not quads:
            ap.error("no 'slot' polygon in the annotation")
        cell = lt.cell_points(quads[0], args.height)
        centre = (lt.cell_points(np.asarray([centres[0]]), args.height)[0]
                  if centres else cell.mean(axis=0))
        source = {"kind": "labelme", "path": str(Path(args.labelme).resolve()),
                  "height_m": args.height,
                  "has_centre_point": bool(centres)}
        z_min = args.z_min if args.z_min is not None else 0.0
        corners = cell
    else:
        payload = json.loads(Path(args.slot_json).read_text(encoding="utf-8"))
        centre = np.asarray(payload["center_m"], dtype=float)
        corners = corners_from_measurement(centre, payload["yaw_deg"],
                                           payload["length_m"], payload["width_m"])
        source = {"kind": "slot_measurement",
                  "path": str(Path(args.slot_json).resolve())}
        z_min = args.z_min if args.z_min is not None else float(
            payload.get("rim_z_m", payload.get("height_m", 0.0)))

    if args.z_max is None:
        args.z_max = z_min + args.rise_mm / 1000.0
    corners = expand(corners, args.margin_mm / 1000.0)
    zone = {
        "side_trigger_gap_mm": float(args.side_trigger_mm),
        "schema": SCHEMA,
        "frame": "cell",
        "centre_m": [float(v) for v in np.asarray(centre)[:2]],
        "corners_m": [[float(v) for v in c] for c in corners],
        "z_min": float(z_min),
        "z_max": float(args.z_max),
        "margin_mm": args.margin_mm,
        "source": source,
    }
    text = json.dumps(zone, indent=1)
    if args.out:
        Path(args.out).write_text(text + "\n", encoding="utf-8")
        print(f"zone {args.out}")
    else:
        print(text)
    sz = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1) * 1000
    print(f"footprint {sz[0]:.1f} x {sz[1]:.1f} mm, z {z_min:.4f}..{args.z_max:.3f} m")
    if args.z_max > 0.45:
        print(f"NOTE  z_max {args.z_max:.2f} m is beyond arm reach (~0.40 m): "
              f"the gate is permissive, the tray still cannot be higher")
    return 0


if __name__ == "__main__":
    sys.exit(main())
