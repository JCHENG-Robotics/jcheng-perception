#!/usr/bin/env python3
"""Robust top-view tray target from a rough seed: dense seeded edge-fit scan.

box_target's seeded edge fit is fragile: on the translucent grid tray it only
converges when the seed is within ~2 mm and yaw ~0, and the YOLO bbox centre is
biased ~10-15 mm because the mask mixes the tray's top and near side faces. So
instead of one seed we scan a small grid of seeds around the rough location
(fast: all in one process, no per-call overhead) and keep the best edge fit.

Run on the Orin (needs the box_target scripts dir + the perception core):

    PYTHONPATH=<perception>/ros2_ws/src/jcheng_perception_core \
    /home/ckw/venvs/orbbec/bin/python tray_grid_seed.py \
      --image frame.png --config config/cell_piper_x.yaml \
      --intrinsics /home/ckw/top_intrinsics_result.json \
      --seed-x 0.204 --seed-y 0.201 --json

Prints a ``known_rectangle`` CellTarget JSON (same schema box_target emits),
directly usable as ``grasp_mve.py --box-target``.
"""
from __future__ import annotations

import argparse
import itertools
import json
import sys
from pathlib import Path

import numpy as np


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--image", required=True)
    ap.add_argument("--config", required=True)
    ap.add_argument("--intrinsics", required=True)
    ap.add_argument("--frame", default="camera_color_optical_frame")
    ap.add_argument("--scripts", default=None,
                    help="box_target.py dir (default: alongside this script's "
                         "perception scripts)")
    ap.add_argument("--seed-x", type=float, required=True)
    ap.add_argument("--seed-y", type=float, required=True)
    ap.add_argument("--radius-mm", type=float, default=18.0)
    ap.add_argument("--step-mm", type=float, default=3.0)
    ap.add_argument("--yaw-deg", default="-2,0,2")
    ap.add_argument("--length", type=float, default=0.128)
    ap.add_argument("--width", type=float, default=0.086)
    ap.add_argument("--height", type=float, default=0.017)
    ap.add_argument("--search-px", type=int, default=16)
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--max-rms-mm", type=float, default=2.5)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    scripts = Path(args.scripts) if args.scripts else Path(__file__).resolve().parent
    for p in (str(scripts),):
        if p not in sys.path:
            sys.path.insert(0, p)
    import box_target as bt
    from jcheng_perception_core.known_rectangle import RectangleError

    import cv2

    cam, dist, resolution = bt._load_intrinsics(args.intrinsics)
    transform = bt._load_camera_transform(args.config, args.frame)
    frame = cv2.imread(args.image)
    if frame is None:
        raise SystemExit(f"cannot read {args.image}")
    if (frame.shape[1], frame.shape[0]) != resolution:
        raise SystemExit(f"image {frame.shape[1]}x{frame.shape[0]} != "
                         f"intrinsics {resolution}")
    undistorted = cv2.undistort(frame, cam, dist)
    gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)

    yaws = [float(v) for v in args.yaw_deg.split(",")]
    r = args.radius_mm
    step = args.step_mm
    offs = np.arange(-r, r + 1e-9, step)
    best = None
    best_metric = float("inf")
    tried = 0
    for dx, dy, yaw in itertools.product(offs, offs, yaws):
        sx = args.seed_x + dx / 1000.0
        sy = args.seed_y + dy / 1000.0
        tried += 1
        try:
            res = bt.detect_known_rectangle(
                gray, cam, transform, (sx, sy), np.radians(yaw),
                args.length, args.width, args.height,
                search_px=args.search_px, samples=args.samples)
        except RectangleError:
            continue
        metric = max(edge.max_m for edge in res.edges)
        if metric < best_metric:
            best_metric = metric
            best = (res, (sx, sy), np.radians(yaw))

    if best is None:
        print(f"no fit in grid ({tried} seeds tried)", file=sys.stderr)
        return 1
    res, seed_xy, seed_yaw = best
    rms_mm = max(edge.rms_m for edge in res.edges) * 1e3
    payload = bt._result_summary([(res, seed_xy, seed_yaw, None)],
                                 resolution, "grid")
    # Emit the same corrected target the box_target CLI emits: the config's
    # view_bias is applied to the emitted document, not to the detection
    # geometry, so the seed/grid stay in the raw detector frame. Newer
    # box_target revisions dropped the bias (owner decision 2026-12-05), so
    # apply it only when the deployed module still has it.
    if hasattr(bt, "apply_view_bias"):
        payload = bt.apply_view_bias(
            bt.load_cell_frame(args.config), args.frame, payload)
    payload["grid_tried"] = tried
    payload["grid_step_mm"] = step
    payload["grid_radius_mm"] = r
    if rms_mm > args.max_rms_mm:
        print(f"best fit rms {rms_mm:.2f} mm > {args.max_rms_mm} mm threshold",
              file=sys.stderr)
        return 3
    if args.json:
        print(json.dumps(payload, indent=1, sort_keys=True))
    else:
        c = payload["center_m"]
        print(f"tray x={c[0]:.4f} y={c[1]:.4f} yaw={payload['yaw_deg']:.2f} "
              f"rms={payload['edge_rms_mm']:.2f}mm tried={tried}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
