#!/usr/bin/env python3
"""Side-view seating check: is the tray down and centred in the slot?

The side camera sees, from the table up: the black plate (near long edge and
both short corners), the tray above/in it, and the background. Two things are
measurable and independent of the top camera:

* **down** - the tray's bottom row against the plate's top row (``gap``);
* **centred** - the tray silhouette's left/right margins against the plate's
  own silhouette.

A reference frame of a *known-good* seating is required, because the plate is
not symmetric in the image (its near apron is wider on one side) and the camera
moves: what matters is deviation from that state, not an absolute geometry.

    # once, with the tray hand-seated correctly
    python3 side_slot_check.py --image side_seated.png --calibrate ref.json
    # every attempt
    python3 side_slot_check.py --image now.png --reference ref.json

The black plate is visible around the tray only at the two short corners once
the tray is down - the middle of the near long edge is covered by the tray, so
"the three edges are complete" describes an EMPTY slot and must not be used as
a success test (measured 2026-12-05: the middle sits 73 px lower than the
corners in a correct seating).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def _mask_plate(gray, dark_thresh, y_start_frac):
    """The black plate: the widest flat dark component in the lower frame."""
    import cv2

    dark = (gray < dark_thresh).astype(np.uint8)
    dark[: int(gray.shape[0] * y_start_frac), :] = 0
    count, labels, stats, _ = cv2.connectedComponentsWithStats(dark, 8)
    # The plate is by far the widest flat dark band (~370 px). When the tray
    # sits in it the visible band is thin, so width - not area - identifies it.
    wide, best = [], None
    for index in range(1, count):
        x, y, w, h, area = (int(v) for v in stats[index])
        if h < 10 or area < 600 or w / float(h) < 2.5:
            continue
        if w >= 250:
            wide.append((area, index))
        if best is None or w > best[0]:
            best = (w, index)
    if wide:
        return labels == max(wide)[1], stats[max(wide)[1]]
    if best is not None:
        return labels == best[1], stats[best[1]]
    if best is None:
        return None, None
    return labels == best[1], stats[best[1]]


def profile(image_path, dark_thresh=60, y_start_frac=0.45):
    """Plate band + its per-column top row (the near apron's top contour).

    The contour is not flat: the plate recedes with perspective, so an absolute
    drop means nothing. Everything below compares a frame against an EMPTY-slot
    frame taken from the same camera position; where the tray sits, the contour
    drops by tens of pixels and that difference is the tray's silhouette.
    """
    import cv2

    image = cv2.imread(str(image_path))
    if image is None:
        raise SystemExit(f"cannot read {image_path}")
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    plate, stats = _mask_plate(gray, dark_thresh, y_start_frac)
    if plate is None:
        raise SystemExit("no black plate component found")
    x0, y0, w, h = (int(v) for v in stats[:4])
    tops = []
    for x in range(x0, x0 + w):
        column = np.where(plate[:, x])[0]
        tops.append(int(column[0]) if column.size else y0 + h)
    return {"image": str(Path(image_path).resolve()),
            "plate_bbox_px": [x0, y0, x0 + w, y0 + h], "tops": tops}


def coverage(now, empty, cover_tol_px=15, max_shift_px=4):
    """Tray silhouette from (now - empty) on the plate's top contour.

    The plate's component bbox moves with the tray (its top row is cut), so the
    frames are aligned on the x range only and the profiles are compared over
    their overlap.
    """
    n0, n1 = now["plate_bbox_px"][0], now["plate_bbox_px"][2]
    e0, e1 = empty["plate_bbox_px"][0], empty["plate_bbox_px"][2]
    if abs(n0 - e0) > max_shift_px or abs(n1 - e1) > max_shift_px:
        raise SystemExit(
            "plate x-range moved between the frames (%d..%d vs %d..%d): the "
            "camera moved, re-shoot the empty reference" % (n0, n1, e0, e1))
    lo, hi = max(n0, e0), min(n1, e1)
    now_tops = np.asarray(now["tops"][lo - n0: hi - n0], float)
    empty_tops = np.asarray(empty["tops"][lo - e0: hi - e0], float)
    delta = now_tops - empty_tops
    covered = delta > cover_tol_px
    if not covered.any():
        return {"covered": False, "max_delta_px": float(delta.max())}
    idx = np.where(covered)[0]
    c0, c1 = int(idx[0]) + lo, int(idx[-1]) + lo
    return {
        "covered": True,
        "span_px": [c0, c1],
        "width_px": c1 - c0,
        "centre_px": (c0 + c1) / 2.0,
        "drop_px": int(np.median(delta[idx])),
        "max_delta_px": float(delta.max()),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image", required=True, help="frame to check")
    ap.add_argument("--empty", help="empty-slot frame from the same camera pose")
    ap.add_argument("--calibrate", metavar="REF_JSON",
                    help="write the reference from a known-good seat")
    ap.add_argument("--reference", metavar="REF_JSON")
    ap.add_argument("--dark-thresh", type=int, default=60)
    ap.add_argument("--cover-tol-px", type=int, default=15)
    ap.add_argument("--y-start", type=float, default=0.45)
    ap.add_argument("--tray-width-mm", type=float, default=128.0)
    ap.add_argument("--tol-mm", type=float, default=1.0,
                    help="slot clearance: still counts as seated within this")
    ap.add_argument("--min-drop-frac", type=float, default=0.8)
    args = ap.parse_args(argv)

    now = profile(args.image, args.dark_thresh, args.y_start)

    if args.calibrate:
        if not args.empty:
            ap.error("--calibrate needs --empty (same camera pose, slot empty)")
        empty = profile(args.empty, args.dark_thresh, args.y_start)
        cov = coverage(now, empty, args.cover_tol_px)
        if not cov.get("covered"):
            ap.error("the calibration frame does not cover the plate; is the "
                     "tray really seated?")
        scale = cov["width_px"] / args.tray_width_mm
        ref = {"empty_tops": empty["tops"],
               "empty_plate_bbox_px": empty["plate_bbox_px"],
               "seated": cov, "tray_width_mm": args.tray_width_mm,
               "px_per_mm": scale,
               "empty_image": empty["image"],
               "seated_image": now["image"]}
        Path(args.calibrate).write_text(json.dumps(ref, indent=1) + "\n",
                                        encoding="utf-8")
        print(f"reference written {args.calibrate}")
        print(f"  plate {empty['plate_bbox_px']}, tray span {cov['span_px']} = "
              f"{cov['width_px']} px -> {scale:.2f} px/mm")
        print(f"  drop {cov['drop_px']} px (max {cov['max_delta_px']:.0f})")
        return 0

    if not args.reference:
        ap.error("give --calibrate or --reference")
    ref = json.loads(Path(args.reference).read_text(encoding="utf-8"))
    empty = {"plate_bbox_px": ref["empty_plate_bbox_px"], "tops": ref["empty_tops"]}
    mm = 1.0 / ref["px_per_mm"]
    cov = coverage(now, empty, args.cover_tol_px)
    print(f"image     {args.image}   {ref['px_per_mm']:.2f} px/mm")
    print(f"plate     {now['plate_bbox_px']}")
    if not cov.get("covered"):
        print(f"FAIL  empty  max contour delta {cov['max_delta_px']:.0f} px: "
              f"nothing is over the plate")
        print("\nSEATED: False")
        return 3

    ref_cov = ref["seated"]
    dx_mm = (cov["centre_px"] - ref_cov["centre_px"]) * mm
    dw_mm = (cov["width_px"] - ref_cov["width_px"]) * mm
    drop_need = args.min_drop_frac * ref_cov["drop_px"]
    checks = [
        ("down", cov["drop_px"] >= drop_need,
         f"drop {cov['drop_px']} px (need >= {drop_need:.0f})"),
        ("centred", abs(dx_mm) <= args.tol_mm,
         f"centre {dx_mm:+.2f} mm vs the reference seat"),
        ("width", abs(dw_mm) <= 2.0 * args.tol_mm,
         f"covered span {dw_mm:+.2f} mm vs reference"),
    ]
    print(f"covered   span {cov['span_px']} = {cov['width_px']} px, "
          f"centre {cov['centre_px']:.0f} px, drop {cov['drop_px']} px")
    for name, ok, detail in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name:8} {detail}")
    good = all(ok for _, ok, _ in checks)
    print(f"\nSEATED: {good}")
    return 0 if good else 3


if __name__ == "__main__":
    sys.exit(main())
