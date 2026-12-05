#!/usr/bin/env python3
"""YOLO pose model -> pick target (CellTarget seed or refined target).

Two heads are understood:

``centre_grasp`` (our labelme head, 3 keypoints)
    kp0 = tray centre, kp1/kp2 = long-edge midpoints. The jaw axis is kp1-kp2,
    so the tray long-axis yaw is that axis + 90 deg.

``corners`` (the 2026-12-02 head, 4 keypoints)
    BL, BR, FR, FL in ``known_rectangle.rectangle_corners`` order; the yaw
    comes from the long edge.

The keypoints are mapped pixel -> cell plane at ``--height`` with the same
top-camera calibration the rest of the chain uses, so the output has the exact
schema ``grasp_mve.py --box-target`` takes. ``--dense`` additionally stages the
frame on the Orin and runs the validated seeded edge fit (yaw-centred).

    python3 pose_to_target.py --weights traypose_20261205/weights/best_noaug150.pt \
      --image labelme_20261205/top_F1.png --out /tmp/f1_pose.json
    python3 pose_to_target.py --weights ... --image top_F6.png --dense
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

import top_camera as tc  # noqa: E402
import labelme_to_target as lt  # noqa: E402

HEADS = {"centre_grasp": 3, "corners": 4}


def detect(weights, image, imgsz, conf, device):
    from ultralytics import YOLO

    model = YOLO(str(weights))
    result = model.predict(str(image), imgsz=imgsz, conf=conf, device=device,
                           verbose=False)[0]
    if not len(result.boxes):
        return None
    best = int(np.argmax([float(c) for c in result.boxes.conf]))
    kp = np.asarray([[float(v) for v in pair]
                     for pair in result.keypoints.xy[best]])
    return {"confidence": float(result.boxes.conf[best]),
            "box": [float(v) for v in result.boxes.xyxy[best]],
            "keypoints_px": kp,
            "kpt_shape": int(kp.shape[0])}


def target_from_centre_grasp(kp_px, height_m):
    cell = lt.cell_points(kp_px, height_m)
    centre = cell[0]
    axis = cell[1] - cell[2]
    yaw = lt._wrap_half_pi(math.degrees(math.atan2(axis[1], axis[0])) + 90.0)
    opening = float(np.linalg.norm(axis)) * 1000.0
    checks = []
    mid = cell[1:3].mean(axis=0)
    offset = float(np.linalg.norm(mid - centre)) * 1000.0
    if offset > 5.0:
        checks.append(f"centre {offset:.1f} mm off the grasp midpoint")
    if not (55.0 <= opening <= 110.0):
        checks.append(f"grasp opening {opening:.1f} mm outside 55..110 mm")
    return centre, float(yaw), {"grasp_points_m": [[float(v) for v in p]
                                                  for p in cell[1:3]],
                                "grasp_opening_mm": opening,
                                "centre_offset_mm": offset}, checks


def target_from_corners(kp_px, height_m):
    _, centre, yaw, _, sizes = lt.rectangle_from_quad(kp_px, height_m)
    checks = []
    if sizes[0] and not (0.5 * lt.TRAY_LENGTH_MM / 1000.0 <= sizes[0] <= 1.05
                         * lt.TRAY_LENGTH_MM / 1000.0):
        checks.append(f"corner box reads {sizes[0] * 1000:.1f} mm long edge vs "
                      f"known {lt.TRAY_LENGTH_MM:.0f} mm")
    return centre, float(yaw), {"size_mm": [float(v * 1000) for v in sizes]}, checks


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--image", required=True)
    ap.add_argument("--head", choices=sorted(HEADS), default=None,
                    help="default: inferred from the model's keypoint count")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--device", default=0)
    ap.add_argument("--height", type=float, default=0.044,
                    help="tray top-face height for the pixel -> cell mapping, m")
    ap.add_argument("--dense", action="store_true",
                    help="refine on the Orin with the dense seeded edge fit")
    ap.add_argument("--host", default="ckw@192.168.5.31")
    ap.add_argument("--perception",
                    default="/home/ckw/jcheng-perception-servo-20261202")
    ap.add_argument("--box-height", type=float, default=0.017)
    ap.add_argument("--radius-mm", type=float, default=16.0)
    ap.add_argument("--step-mm", type=float, default=3.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    image = Path(args.image).resolve()
    det = detect(args.weights, image, args.imgsz, args.conf, args.device)
    if det is None:
        print(f"ERROR: no detection in {image}", file=sys.stderr)
        return 2
    head = args.head or {3: "centre_grasp", 4: "corners"}.get(det["kpt_shape"])
    if head is None:
        print(f"ERROR: model emits {det['kpt_shape']} keypoints; pass --head",
              file=sys.stderr)
        return 2
    if HEADS[head] != det["kpt_shape"]:
        print(f"ERROR: --head {head} expects {HEADS[head]} keypoints, model "
              f"gives {det['kpt_shape']}", file=sys.stderr)
        return 2

    if head == "centre_grasp":
        centre, yaw, extra, checks = target_from_centre_grasp(
            det["keypoints_px"], args.height)
    else:
        centre, yaw, extra, checks = target_from_corners(
            det["keypoints_px"], args.height)
    centre_px = (det["keypoints_px"][0] if head == "centre_grasp"
                 else det["keypoints_px"].mean(axis=0))
    x, y = float(centre[0]), float(centre[1])

    print(f"image      {image}")
    print(f"model      {args.weights}  head={head}  conf={det['confidence']:.3f}")
    print(f"box_px     {[round(v, 1) for v in det['box']]}")
    print(f"keypoints  {[[round(float(v), 1) for v in p] for p in det['keypoints_px']]}")
    print(f"target     x={x:.4f} y={y:.4f} yaw={yaw:+.2f} deg "
          f"(height {args.height * 1000:.1f} mm)")
    for key, value in extra.items():
        if key == "grasp_points_m":
            print(f"grasp      {np.array2string(np.asarray(value), precision=4)}")
        else:
            print(f"{key:10} {value}" if not isinstance(value, list)
                  else f"{key:10} {[round(v, 1) for v in value]}")
    for check in checks:
        print(f"CHECK      {check}")

    if args.dense:
        key = str(Path.home() / ".ssh/id_ed25519_armpi")
        work = Path(args.out).resolve().parent if args.out else image.parent
        remote_dir = f"/home/ckw/tmp/posetarget_{work.name}"
        tc.ssh(args.host, key, f"mkdir -p {remote_dir}")
        tc.scp(str(image), f"{args.host}:{remote_dir}/frame.png", key)
        target = tc.dense_refine(args.host, key, args.perception,
                               f"{remote_dir}/frame.png", x, y,
                               args.radius_mm, args.step_mm, yaw_deg=yaw,
                               height_m=args.box_height)
        if not target:
            print("ERROR: dense scan found no known_rectangle", file=sys.stderr)
            return 2
        out = Path(args.out) if args.out else image.with_suffix(".pose.target.json")
        out.write_text(json.dumps(target, indent=1), encoding="utf-8")
        print(f"REFINED    x={target['center_m'][0]:.4f} "
              f"y={target['center_m'][1]:.4f} yaw={target['yaw_deg']:.2f} "
              f"rms={target['edge_rms_mm']:.2f}mm -> {out}")
        print(f"\n  grasp_mve.py --stage run --box-target {out}")
        return 0

    seed = {
        "center_m": [x, y, 0.0],
        "yaw_deg": yaw,
        "yaw_source": f"pose:{head}",
        "height_m": args.height,
        "source": "pose",
        "confidence": det["confidence"],
        "box_px": det["box"],
        "centre_px": [float(v) for v in centre_px],
        "keypoints_px": [[float(v) for v in p] for p in det["keypoints_px"]],
        "checks": checks,
        **extra,
    }
    out = Path(args.out) if args.out else image.with_suffix(".pose.seed.json")
    out.write_text(json.dumps(seed, indent=1), encoding="utf-8")
    print(f"wrote seed {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
