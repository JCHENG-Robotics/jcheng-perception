#!/usr/bin/env python3
"""Bootstrap labelme drafts from a tray pose model (review, then correct).

The 2026-12-02 pose model already finds the tray on new top frames, so the
slow part of growing a dataset (drawing every polygon by hand) can be replaced
by "review and fix". This script runs a 4-keypoint pose model over a folder of
frames and writes one labelme JSON per frame containing exactly the shapes
``labelme_to_yolo_pose.py`` consumes::

    tray        polygon over the top face (BL, BR, FR, FL)
    tray_center point at the top-face centre
    grasp       two points at the long-edge midpoints

Open the drafts in labelme, correct them, and the same JSON becomes training
truth. Draft provenance is recorded in ``flags`` (``draft_source`` = model name,
``draft_confidence``) so a later review can tell drafts from reviewed labels.

    python3 boot_pose_labels.py --frames DIR --out DIR
    python3 boot_pose_labels.py --frames DIR --out DIR --weights <4-kp .pt>
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

DEFAULT_WEIGHTS = "/opt/jcheng/models/tray_pose_20261202/best.pt"
IMAGE_SUFFIXES = (".png", ".jpg", ".jpeg", ".bmp")


def corners_to_shapes(kp_px):
    """BL, BR, FR, FL -> (polygon, centre, [grasp_a, grasp_b]).

    In the rectangle frame BL=(-L,-W), BR=(-L,+W), FR=(+L,+W), FL=(+L,-W), so
    BR-FR and FL-BL are the two long edges.
    """
    kp = np.asarray(kp_px, dtype=float)
    bl, br, fr, fl = kp
    centre = kp.mean(axis=0)
    grasp_a = (br + fr) / 2.0
    grasp_b = (fl + bl) / 2.0
    return [bl, br, fr, fl], centre, [grasp_a, grasp_b]


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frames", required=True, help="folder of top frames")
    ap.add_argument("--out", required=True, help="folder for the labelme drafts")
    ap.add_argument("--weights", default=DEFAULT_WEIGHTS)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.30)
    ap.add_argument("--device", default=0)
    ap.add_argument("--overwrite", action="store_true",
                    help="replace existing JSONs (default: skip them, so a "
                         "reviewed file is never clobbered)")
    args = ap.parse_args(argv)

    from ultralytics import YOLO

    frames = Path(args.frames).resolve()
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    images = sorted(p for p in frames.iterdir()
                    if p.suffix.lower() in IMAGE_SUFFIXES)
    if not images:
        print(f"ERROR: no images in {frames}", file=sys.stderr)
        return 2

    model = YOLO(args.weights)
    kp_count = int(getattr(model.model, "kpt_shape", [0])[0])
    if kp_count != 4:
        print(f"ERROR: {args.weights} emits {kp_count} keypoints; this "
              f"bootstrapper needs a 4-corner model", file=sys.stderr)
        return 2

    written, skipped, missed = 0, 0, []
    for image in images:
        dst = out / f"{image.stem}.json"
        if dst.exists() and not args.overwrite:
            skipped += 1
            continue
        result = model.predict(str(image), imgsz=args.imgsz, conf=args.conf,
                               device=args.device, verbose=False)[0]
        if not len(result.boxes):
            missed.append(image.name)
            continue
        best = int(np.argmax([float(c) for c in result.boxes.conf]))
        kp = np.asarray([[float(v) for v in pair]
                         for pair in result.keypoints.xy[best]])
        polygon, centre, grasps = corners_to_shapes(kp)
        payload = {
            "version": "5.2.1",
            "flags": {"draft_source": Path(args.weights).name,
                      "draft_confidence": round(float(result.boxes.conf[best]), 4)},
            "shapes": [
                {"label": "tray",
                 "points": [[round(float(u), 2), round(float(v), 2)]
                            for u, v in polygon],
                 "group_id": None, "shape_type": "polygon", "flags": {}},
                {"label": "tray_center",
                 "points": [[round(float(centre[0]), 2),
                             round(float(centre[1]), 2)]],
                 "group_id": None, "shape_type": "point", "flags": {}},
            ] + [
                {"label": "grasp",
                 "points": [[round(float(g[0]), 2), round(float(g[1]), 2)]],
                 "group_id": None, "shape_type": "point", "flags": {}}
                for g in grasps
            ],
            "imagePath": image.name,
            "imageData": None,
            "imageHeight": int(result.orig_shape[0]),
            "imageWidth": int(result.orig_shape[1]),
        }
        dst.write_text(json.dumps(payload, indent=1) + "\n", encoding="utf-8")
        written += 1

    print(f"frames    {len(images)} in {frames}")
    print(f"drafts    {written} written, {skipped} kept (already present), "
          f"{len(missed)} no detection")
    for name in missed:
        print(f"MISS      {name}")
    print(f"out       {out}")
    print(f"\nreview in labelme:\n  labelme {out} --labels "
          f"{HERE / 'labelme_20261205' / 'labels.txt'} --validate-label exact")
    return 0


if __name__ == "__main__":
    sys.exit(main())
