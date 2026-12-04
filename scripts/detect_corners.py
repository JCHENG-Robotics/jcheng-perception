#!/usr/bin/env python3
"""Segmentation mask -> four outer corners JSON (feeds servo_align.py).

Runs a YOLO11 segmentation model on one image, takes the highest-confidence
mask, fits the minimum-area rectangle to it and writes the four corners. This
is the bridge between the trained tray/slot models and ``servo_align.align``.

    <gpu-venv>/python detect_corners.py --weights W.pt --image frame.jpg \
        --out corners.json [--conf 0.35]

Output JSON: {"corners_px": [[x,y]*4], "centre_px": [x,y],
             "size_px": [long, short], "aspect": a, "confidence": c}
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from refine_corners import refine


def _from_corners(corners):
    c = np.asarray(corners, dtype=np.float64)
    d = np.linalg.norm(np.roll(c, -1, axis=0) - c, axis=1)
    long_side, short_side = float(max(d)), float(min(d))
    return {
        "centre_px": [round(float(c[:, 0].mean()), 2),
                      round(float(c[:, 1].mean()), 2)],
        "size_px": [round(long_side, 1), round(short_side, 1)],
        "aspect": round(long_side / max(short_side, 1e-6), 3),
    }


def mask_corners(image, weights, conf=0.35):
    from ultralytics import YOLO

    model = YOLO(str(weights))
    result = model.predict(image, conf=conf, verbose=False)[0]
    if result.masks is None or len(result.masks.data) == 0:
        return None
    index = int(np.argmax(result.boxes.conf.cpu().numpy()))
    mask = (result.masks.data[index].cpu().numpy() > 0.5).astype(np.uint8)
    if mask.shape != image.shape[:2]:
        mask = cv2.resize(mask, (image.shape[1], image.shape[0]),
                          interpolation=cv2.INTER_NEAREST)
    # largest contour of the predicted mask
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    (cx, cy), (w, h), angle = cv2.minAreaRect(contour)
    long_side, short_side = max(w, h), min(w, h)
    if short_side < 1e-6:
        return None
    box = cv2.boxPoints(((cx, cy), (w, h), angle))
    return {
        "corners_px": [[round(float(x), 2), round(float(y), 2)] for x, y in box],
        "centre_px": [round(float(cx), 2), round(float(cy), 2)],
        "size_px": [round(float(long_side), 1), round(float(short_side), 1)],
        "aspect": round(float(long_side / short_side), 3),
        "confidence": float(result.boxes.conf[index]),
    }


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", required=True)
    parser.add_argument("--image", required=True)
    parser.add_argument("--out", default=None)
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--refine", action="store_true",
                        help="snap the mask seed onto the true edges")
    args = parser.parse_args(argv)
    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit("cannot read {}".format(args.image))
    payload = mask_corners(image, args.weights, args.conf)
    if payload is None:
        print("no mask above conf {:.2f}".format(args.conf))
        return 2
    if args.refine:
        corners, meta = refine(image, payload["corners_px"])
        payload["corners_px"] = [[round(float(x), 2), round(float(y), 2)]
                                 for x, y in corners]
        payload.update(_from_corners(corners))
        payload["refine"] = meta
    payload["image"] = str(args.image)
    payload["weights"] = str(args.weights)
    text = json.dumps(payload, indent=1)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
