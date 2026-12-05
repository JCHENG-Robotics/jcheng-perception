#!/usr/bin/env python3
"""labelme annotations -> YOLO11-pose dataset for the tray.

Two heads are supported, both built from the same three labelme shapes
(``tray`` 4-point polygon, ``tray_center`` point, two ``grasp`` points):

``--keypoints centre_grasp`` (default, 3 keypoints)
    0 tray_center   1 grasp_a   2 grasp_b
    grasp_a/b are the long-edge midpoints, ordered along the cell +y image
    direction so the order does not depend on where the operator started
    drawing. This head gives the TCP point and the jaw axis directly.

``--keypoints corners`` (4 keypoints, the existing tray_pose convention)
    BL, BR, FR, FL as ``known_rectangle.rectangle_corners`` orders them:
    (-L,-W), (-L,+W), (+L,+W), (+L,-W) in the tray frame (u = long axis).

Output is the ultralytics pose format, one line per image::

    class cx cy w h  kx1 ky1 v1  kx2 ky2 v2 ...      (all normalised)

    python3 labelme_to_yolo_pose.py --preview
    python3 labelme_to_yolo_pose.py --keypoints corners \
      --out traypose_corners_20261205
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "jcheng-perception" / "ros2_ws" / "src"
                      / "jcheng_perception_core"))

import labelme_to_target as lt  # noqa: E402

HEADS = {
    "centre_grasp": {
        "names": ("tray_center", "grasp_a", "grasp_b"),
        "flip_idx": [0, 2, 1],
    },
    "corners": {
        "names": ("bl", "br", "fr", "fl"),
        "flip_idx": [1, 0, 3, 2],
    },
}


def _order_grasp_pair(centre, grasps, height_m):
    """Return the pair ordered along the cell +y image direction."""
    if len(grasps) > 2:
        grasps = sorted(
            grasps,
            key=lambda p: -float(np.linalg.norm(np.asarray(p) - centre)))[:2]
    a, b = (np.asarray(g, dtype=float) for g in grasps[:2])
    cell_centre = lt.cell_points(np.asarray([centre]), height_m)[0]
    plus_y_px = lt.cell_to_pixel(
        np.asarray([[cell_centre[0], cell_centre[1] + 0.03]]), height_m)[0]
    direction = plus_y_px - centre
    if np.linalg.norm(direction) < 1e-6:
        direction = np.array([0.0, -1.0])
    if float(np.dot(a - centre, direction)) < float(np.dot(b - centre, direction)):
        a, b = b, a
    return a, b


def _order_corners(quad, height_m):
    """Order the labelled quad as BL, BR, FR, FL (known_rectangle order)."""
    from jcheng_perception_core.known_rectangle import rectangle_corners

    _, centre_m, yaw_deg, _, _ = lt.rectangle_from_quad(quad, height_m)
    ideal = lt.cell_to_pixel(
        rectangle_corners(centre_m, np.radians(yaw_deg), 0.128, 0.086),
        height_m)
    order, used = [], set()
    for target in ideal:
        distances = [np.linalg.norm(np.asarray(p) - target) for p in quad]
        ranked = [d if i not in used else np.inf for i, d in enumerate(distances)]
        index = int(np.argmin(ranked))
        used.add(index)
        order.append(np.asarray(quad[index], dtype=float))
    return np.asarray(order)


def load_sample(json_path: Path, head: str, height_m: float,
                centre_label: str, grasp_label: str):
    """Return (image_path, bbox_px, keypoints_px, notes) or Nones."""
    payload = json.loads(json_path.read_text(encoding="utf-8"))
    if "shapes" not in payload:
        return None, None, None, None  # not a labelme file (report, target...)
    image_name = payload.get("imagePath") or json_path.with_suffix(".png").name
    image = (json_path.parent / image_name).resolve()
    quads = lt.shapes_of(payload, "tray")
    centres = lt.point_shapes_of(payload, centre_label)
    grasps = lt.point_shapes_of(payload, grasp_label)
    if not quads:
        return None, None, None, f"{json_path.name}: no 'tray' polygon"
    quad = quads[0]
    if head == "centre_grasp":
        if not centres or len(grasps) < 2:
            return None, None, None, (
                f"{json_path.name}: need {centre_label} + two {grasp_label} "
                f"(got {len(centres)}/{len(grasps)})")
        centre = np.asarray(centres[0], dtype=float)
        a, b = _order_grasp_pair(centre, grasps, height_m)
        keypoints = np.asarray([centre, a, b])
    else:
        keypoints = _order_corners(quad, height_m)
    x0, y0 = quad.min(axis=0)
    x1, y1 = quad.max(axis=0)
    notes = []
    if (x1 - x0) < 4.0 or (y1 - y0) < 4.0:
        notes.append(f"{json_path.name}: bbox {x1 - x0:.1f}x{y1 - y0:.1f} px")
    return image, np.asarray([x0, y0, x1, y1]), keypoints, notes


def to_line(bbox_px, keypoints_px, image_w, image_h):
    x0, y0, x1, y1 = bbox_px
    parts = ["0 {:.6f} {:.6f} {:.6f} {:.6f}".format(
        (x0 + x1) / 2.0 / image_w, (y0 + y1) / 2.0 / image_h,
        (x1 - x0) / image_w, (y1 - y0) / image_h)]
    for kx, ky in keypoints_px:
        parts.append(f"{kx / image_w:.6f} {ky / image_h:.6f} 2")
    return " ".join(parts)


def preview(image, bbox_px, keypoints_px, names, out_path):
    frame = cv2.imread(str(image))
    if frame is None:
        return False
    x0, y0, x1, y1 = (int(round(v)) for v in bbox_px)
    cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 200, 0), 2)
    palette = ((0, 0, 255), (255, 128, 0), (255, 0, 255), (0, 255, 255))
    for (kx, ky), name, colour in zip(keypoints_px, names,
                                      palette[:len(names)]):
        cv2.drawMarker(frame, (int(round(kx)), int(round(ky))), colour,
                       cv2.MARKER_CROSS, 14, 2)
        cv2.putText(frame, name, (int(kx) + 5, int(ky) - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1, cv2.LINE_AA)
    cv2.imwrite(str(out_path), frame)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", nargs="+", default=[str(HERE / "labelme_20261205")],
                    help="one or more directories of labelme JSONs")
    ap.add_argument("--out", default=None)
    ap.add_argument("--keypoints", choices=sorted(HEADS),
                    default="centre_grasp")
    ap.add_argument("--height", type=float, default=0.044,
                    help="tray top-face height used for keypoint ordering, m")
    ap.add_argument("--centre-label", default="tray_center")
    ap.add_argument("--grasp-label", default="grasp")
    ap.add_argument("--val-frac", type=float, default=0.2)
    ap.add_argument("--preview", action="store_true")
    args = ap.parse_args(argv)

    head = HEADS[args.keypoints]
    out = Path(args.out).resolve() if args.out else (
        HERE / ("traypose_20261205" if args.keypoints == "centre_grasp"
                else "traypose_corners_20261205"))
    sources = [Path(p).resolve() for p in args.src]
    src = sources[0] if len(sources) == 1 else Path("+".join(
        s.name for s in sources))
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        (out / "yolo" / sub).mkdir(parents=True, exist_ok=True)
    prev_dir = out / "preview"
    if args.preview:
        prev_dir.mkdir(parents=True, exist_ok=True)

    samples, skipped = [], []
    json_paths = [p for source in sources for p in sorted(source.glob("*.json"))]
    seen = set()
    for path in json_paths:
        if path.stem in seen:
            skipped.append(f"{path.name}: duplicate stem, skipped")
            continue
        seen.add(path.stem)
        image, bbox, keypoints, notes = load_sample(
            path, args.keypoints, args.height, args.centre_label,
            args.grasp_label)
        if image is None:
            if notes:
                skipped.append(notes)
            continue
        samples.append((path, image, bbox, keypoints, notes))
    if not samples:
        print("ERROR: no usable annotations\n" + "\n".join(skipped),
              file=sys.stderr)
        return 2

    # deterministic split by a content hash: adding images later only moves
    # the frames whose hash lands on the wrong side, not the whole split
    samples.sort(key=lambda s: hashlib.sha1(s[0].stem.encode()).hexdigest())
    n_val = 1 if len(samples) < 3 else max(
        1, int(round(len(samples) * args.val_frac)))
    n_val = min(n_val, len(samples) - 1)
    val_names = {s[0].stem for s in samples[:n_val]}

    report = {"src": str(src), "head": args.keypoints,
              "keypoints": list(head["names"]), "height_m": args.height,
              "images": [], "skipped": skipped}
    for json_path, image, bbox, keypoints, notes in samples:
        frame = cv2.imread(str(image))
        if frame is None:
            skipped.append(f"{json_path.name}: cannot read {image}")
            continue
        h, w = frame.shape[:2]
        split = "val" if json_path.stem in val_names else "train"
        (out / "yolo" / "labels" / split / f"{json_path.stem}.txt").write_text(
            to_line(bbox, keypoints, w, h) + "\n", encoding="utf-8")
        dst = out / "yolo" / "images" / split / f"{json_path.stem}{image.suffix}"
        if not dst.exists():
            shutil.copy2(image, dst)
        if args.preview:
            preview(image, bbox, keypoints, head["names"],
                    prev_dir / f"{json_path.stem}.png")
        report["images"].append({
            "id": json_path.stem, "split": split, "image": str(image),
            "bbox_px": [float(v) for v in bbox],
            "keypoints_px": [[float(v) for v in p] for p in keypoints],
            "notes": notes,
        })

    (out / "yolo" / "data.yaml").write_text("\n".join([
        f"path: {out / 'yolo'}",
        "train: images/train",
        "val: images/val",
        "names:",
        "  0: tray",
        f"kpt_shape: [{len(head['names'])}, 3]",
        f"flip_idx: {head['flip_idx']}",
        "",
    ]), encoding="utf-8")

    report["data_yaml"] = str(out / "yolo" / "data.yaml")
    report["counts"] = {
        "train": sum(1 for r in report["images"] if r["split"] == "train"),
        "val": sum(1 for r in report["images"] if r["split"] == "val"),
        "skipped": len(skipped),
    }
    (out / "dataset_stats.json").write_text(
        json.dumps(report, indent=1) + "\n", encoding="utf-8")

    print(f"dataset   {out / 'yolo'}   head={args.keypoints} "
          f"kpt={list(head['names'])}")
    print(f"train {report['counts']['train']}  val {report['counts']['val']}  "
          f"skipped {report['counts']['skipped']}")
    for name in skipped:
        print(f"SKIP      {name}")
    for row in report["images"]:
        kx = " ".join(f"({p[0]:.0f},{p[1]:.0f})" for p in row["keypoints_px"])
        print(f"{row['split']:5} {row['id']:4} bbox "
              f"{row['bbox_px'][2] - row['bbox_px'][0]:.0f}x"
              f"{row['bbox_px'][3] - row['bbox_px'][1]:.0f}px  kp {kx}")
    print(f"\ntrain with:\n  python3 train_yolo_pose.py "
          f"--data {out / 'yolo' / 'data.yaml'} --name tray_pose_20261205")
    return 0


if __name__ == "__main__":
    sys.exit(main())
