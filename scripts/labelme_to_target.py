#!/usr/bin/env python3
"""Turn hand-drawn labelme annotations (top-camera view) into a pick target.

Replaces a detector seed with the operator's own labels.
Three annotation kinds are understood:

* ``tray``        - 4-point polygon over the tray **top face** (fallback: gives
                    centre, long-axis yaw and a 128 x 86 mm size check);
* ``tray_center`` - single point at the top-face centre, i.e. where the TCP
                    should sit; when present it wins over the polygon centre;
* ``grasp``       - two points at the midpoints of the two **long (128 mm)
                    edges**. The line between them is the jaw closing axis, i.e.
                    the 86 mm axis, so the tray yaw is that axis + 90 deg. Their
                    midpoint is the grasp centre and the distance between them
                    should read ~86 mm.

Each measurement is converted pixel -> ray -> cell plane at ``--height`` with
the registered top-camera calibration (``top_camera.py``), so
an annotation and the YOLO path stay comparable.

    python3 labelme_to_target.py --json labelme_20261205/top_F1.json
    python3 labelme_to_target.py --json labelme_20261205/top_F1.json --dense

``--dense`` stages the image on the Orin and runs the validated dense seeded
edge fit (``tray_grid_seed.py``) around the annotation, with the yaw sweep
centred on the annotation yaw, printing a ``known_rectangle`` CellTarget JSON
for ``grasp_mve.py --box-target``.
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

import top_camera as tc  # noqa: E402  (registered top-camera geometry)

DEFAULT_LABEL = "tray"
DEFAULT_CENTER_LABEL = "tray_center"
DEFAULT_GRASP_LABEL = "grasp"
TRAY_HEIGHT_M = 0.044
TRAY_LENGTH_MM = 128.0
TRAY_WIDTH_MM = 86.0


def _wrap_half_pi(deg):
    deg = math.degrees(math.atan2(math.sin(math.radians(deg)),
                                  math.cos(math.radians(deg))))
    while deg > 90.0:
        deg -= 180.0
    while deg <= -90.0:
        deg += 180.0
    return deg


def shapes_of(payload, label):
    """Polygon shapes for ``label`` (each an (N, 2) pixel array)."""
    out = []
    for shape in payload.get("shapes", []):
        if label and shape.get("label") != label:
            continue
        pts = shape.get("points") or []
        if len(pts) < 3:
            continue
        out.append(np.asarray(pts, dtype=float))
    return out


def point_shapes_of(payload, label):
    """Point shapes for ``label`` (each an (x, y) pixel pair)."""
    out = []
    for shape in payload.get("shapes", []):
        if label and shape.get("label") != label:
            continue
        if shape.get("shape_type") not in ("point", "circle"):
            continue
        pts = shape.get("points") or []
        if len(pts) >= 1:
            out.append(np.asarray(pts[0], dtype=float))
    return out


def cell_points(points_px, height_m):
    """Pixel points -> cell-frame points on the plane z=height_m.

    ``_pixel_to_cell`` intersects z=0; move along the same ray to the tray top
    so the annotation is not biased by the tray height (0.017 m moves a point
    ~0.4 % of the camera distance, which is 1-3 mm on this cell).
    """
    origin = tc.T_CELL_TOP[:3, 3]
    out = []
    for u, v in points_px:
        on_plane = tc.pixel_to_cell(u, v)
        scale = (height_m - origin[2]) / (on_plane[2] - origin[2])
        out.append(origin[:2] + scale * (on_plane[:2] - origin[:2]))
    return np.asarray(out)


def cell_to_pixel(points_m, height_m):
    """Cell-frame (x, y) on the plane z=height_m -> pixel, with distortion.

    Inverse of :func:`cell_points`; used to define, in the image, which way
    cell +y points (so keypoint ordering does not depend on where the operator
    started the polygon).
    """
    rotation, origin = tc.T_CELL_TOP[:3, :3], tc.T_CELL_TOP[:3, 3]
    k1, k2, p1, p2, k3 = tc.D
    out = []
    for x, y in points_m:
        direction = rotation.T @ (np.array([x, y, height_m]) - origin)
        xn, yn = direction[0] / direction[2], direction[1] / direction[2]
        r2 = xn * xn + yn * yn
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        dx = 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
        dy = p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
        out.append((tc.K[0, 0] * (xn * radial + dx) + tc.K[0, 2],
                    tc.K[1, 1] * (yn * radial + dy) + tc.K[1, 2]))
    return np.asarray(out)


def rectangle_from_quad(points_px, height_m):
    """Return (centre_px, centre_m, yaw_deg, cell_corners, sizes) for a quad."""
    centre_px = points_px.mean(axis=0)
    pts = cell_points(points_px, height_m)
    centre_m = pts.mean(axis=0)

    n = len(pts)
    # for a quad: edges 0,2 vs 1,3 belong to the two axes
    if n == 4:
        len_a = (np.linalg.norm(pts[1] - pts[0]) + np.linalg.norm(pts[2] - pts[3])) / 2
        len_b = (np.linalg.norm(pts[2] - pts[1]) + np.linalg.norm(pts[3] - pts[0])) / 2
        if len_a >= len_b:
            v = (pts[1] - pts[0]) + (pts[2] - pts[3])
            sizes = (len_a, len_b)
        else:
            v = (pts[2] - pts[1]) + (pts[3] - pts[0])
            sizes = (len_b, len_a)
    else:
        # generic polygon: fit the long axis by PCA of the cell points
        centred = pts - centre_m
        cov = centred.T @ centred
        vals, vecs = np.linalg.eigh(cov)
        v = vecs[:, int(np.argmax(vals))]
        sizes = (0.0, 0.0)
    yaw_deg = _wrap_half_pi(math.degrees(math.atan2(v[1], v[0])))
    return centre_px, centre_m, yaw_deg, pts, sizes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--json", required=True, help="labelme JSON next to the image")
    ap.add_argument("--label", default=DEFAULT_LABEL,
                    help=f"top-face polygon label (default {DEFAULT_LABEL!r})")
    ap.add_argument("--center-label", default=DEFAULT_CENTER_LABEL,
                    help=f"centre point label (default {DEFAULT_CENTER_LABEL!r})")
    ap.add_argument("--grasp-label", default=DEFAULT_GRASP_LABEL,
                    help=f"long-edge midpoint label (default {DEFAULT_GRASP_LABEL!r})")
    ap.add_argument("--height", type=float, default=TRAY_HEIGHT_M,
                    help="tray top-face height above the cell plane, m")
    ap.add_argument("--box-height", type=float, default=0.017,
                    help="plane the known-rectangle model is fitted on, m "
                         "(box_target --height; 0.017 is the validated flat "
                         "tray convention, 0.2016 for the stacked series)")
    ap.add_argument("--dense", action="store_true",
                    help="stage the image on the Orin and run the dense seeded "
                         "edge fit, printing a known_rectangle CellTarget")
    ap.add_argument("--host", default="ckw@192.168.5.31")
    ap.add_argument("--perception",
                    default="/home/ckw/jcheng-perception-servo-20261202")
    ap.add_argument("--out", default=None, help="write the target JSON here")
    ap.add_argument("--radius-mm", type=float, default=16.0)
    ap.add_argument("--step-mm", type=float, default=3.0)
    args = ap.parse_args(argv)

    json_path = Path(args.json).resolve()
    payload = json.loads(json_path.read_text(encoding="utf-8"))
    image_name = payload.get("imagePath") or json_path.with_suffix(".png").name
    image = (json_path.parent / image_name).resolve()

    quads = shapes_of(payload, args.label)
    centre_pts = point_shapes_of(payload, args.center_label)
    grasp_pts = point_shapes_of(payload, args.grasp_label)
    if not quads and not centre_pts and len(grasp_pts) < 2:
        print(f"ERROR: need a {args.label!r} polygon, a {args.center_label!r} "
              f"point or two {args.grasp_label!r} points in {json_path}",
              file=sys.stderr)
        return 2

    checks = []
    quad = None
    if quads:
        if len(quads) > 1:
            print(f"WARNING: {len(quads)} {args.label!r} polygons; using the first",
                  file=sys.stderr)
        quad = quads[0]
        quad_cpx, quad_m, quad_yaw, quad_cell, quad_sizes = \
            rectangle_from_quad(quad, args.height)

    # --- yaw and centre, in order of authority -------------------------------
    yaw_deg = None
    yaw_src = None
    centre_px = None
    centre_m = None
    grasp_cell = None
    opening_mm = None

    if len(grasp_pts) >= 2:
        if len(grasp_pts) > 2:
            # keep the widest pair, that is the pair that spans the tray
            best = max(((a, b) for i, a in enumerate(grasp_pts)
                        for b in grasp_pts[i + 1:]),
                       key=lambda ab: float(np.linalg.norm(ab[1] - ab[0])))
            print(f"WARNING: {len(grasp_pts)} {args.grasp_label!r} points; "
                  f"using the widest pair", file=sys.stderr)
        else:
            best = (grasp_pts[0], grasp_pts[1])
        grasp_cell = cell_points(np.asarray(best), args.height)
        axis = grasp_cell[1] - grasp_cell[0]
        opening_mm = float(np.linalg.norm(axis)) * 1000.0
        # jaw axis is the short (86 mm) axis -> tray long axis is +90 deg
        yaw_deg = _wrap_half_pi(math.degrees(math.atan2(axis[1], axis[0])) + 90.0)
        yaw_src = "grasp pair"
        centre_px = (best[0] + best[1]) / 2.0
        centre_m = grasp_cell.mean(axis=0)
        # The line spans the tray's short (86 mm) axis. The registered top
        # calibration reads every length ~20 % small on this tray (inner rim
        # tracing), so compare against the quad's own short side instead of the
        # nominal 86 mm; only fall back to the absolute window without a quad.
        if quads and quad_sizes[0]:
            expected = min(quad_sizes[1] * 1000.0, quad_sizes[0] * 1000.0)
            if abs(opening_mm - expected) > 5.0:
                checks.append(f"grasp opening {opening_mm:.1f} mm vs quad short "
                              f"side {expected:.1f} mm (>5 mm): points are not "
                              f"the two long-edge midpoints")
        elif not (80.0 <= opening_mm <= 100.0):
            checks.append(f"grasp opening {opening_mm:.1f} mm is not ~86 mm "
                          f"(points must be on the OUTER long edges, not the "
                          f"inner rim)")

    if centre_pts:
        if len(centre_pts) > 1:
            print(f"WARNING: {len(centre_pts)} {args.center_label!r} points; "
                  f"using the first", file=sys.stderr)
        cpx = centre_pts[0]
        cm = cell_points(np.asarray([cpx]), args.height)[0]
        if centre_m is not None:
            delta = float(np.linalg.norm(cm - centre_m)) * 1000.0
            if delta > 5.0:
                checks.append(f"centre point is {delta:.1f} mm off the grasp "
                              f"midpoint")
        centre_px, centre_m = cpx, cm
    elif centre_m is None:
        centre_px, centre_m = quad_cpx, quad_m

    if yaw_deg is None:
        yaw_deg, yaw_src = quad_yaw, "quad"
    if quad is not None:
        centre_delta = float(np.linalg.norm(centre_m - quad_m)) * 1000.0
        if centre_delta > 5.0 and (centre_pts or grasp_pts):
            checks.append(f"chosen centre is {centre_delta:.1f} mm off the quad "
                          f"centroid")
        if quad_sizes[0] and (quad_sizes[0] * 1000 > TRAY_LENGTH_MM * 1.05
                              or quad_sizes[0] * 1000 < TRAY_LENGTH_MM * 0.5):
            checks.append(f"quad size {quad_sizes[0] * 1000:.1f} x "
                          f"{quad_sizes[1] * 1000:.1f} mm is far from the known "
                          f"{TRAY_LENGTH_MM:.0f} x {TRAY_WIDTH_MM:.0f} mm")

    x, y = float(centre_m[0]), float(centre_m[1])

    print(f"image      {image}")
    print(f"centre_px  ({centre_px[0]:.1f}, {centre_px[1]:.1f})")
    print(f"target     x={x:.4f} y={y:.4f} yaw={yaw_deg:+.2f} deg "
          f"(yaw from {yaw_src}, height {args.height * 1000:.1f} mm)")
    if opening_mm is not None:
        print(f"grasp      opening {opening_mm:.1f} mm, points "
              f"{np.array2string(grasp_cell, precision=4)}")
    if quad is not None and quad_sizes[0]:
        print(f"quad       centre offset {np.linalg.norm(centre_m - quad_m) * 1000:.1f} mm, "
              f"size {quad_sizes[0] * 1000:.1f} x {quad_sizes[1] * 1000:.1f} mm "
              f"(known {TRAY_LENGTH_MM:.0f} x {TRAY_WIDTH_MM:.0f})")
        ratio = quad_sizes[0] * 1000 / TRAY_LENGTH_MM
        if 0.68 <= ratio <= 0.92:
            print(f"NOTE       quad is {100 * (1 - ratio):.0f}% under the known "
                  f"size: it follows the inner rim (expected on this tray). "
                  f"Fine for the centre/yaw seed; grasp points must sit on the "
                  f"OUTER edge.")
    for check in checks:
        print(f"CHECK      {check}")

    if args.dense:
        if not image.exists():
            print(f"ERROR: image {image} missing (labelme must sit next to it)",
                  file=sys.stderr)
            return 2
        key = str(Path.home() / ".ssh/id_ed25519_armpi")
        work = Path(args.out).resolve().parent if args.out else json_path.parent
        remote_dir = f"/home/ckw/tmp/labelme_{work.name}"
        tc.ssh(args.host, key, f"mkdir -p {remote_dir}")
        tc.scp(str(image), f"{args.host}:{remote_dir}/frame.png", key)
        target = tc.dense_refine(args.host, key, args.perception,
                               f"{remote_dir}/frame.png", x, y,
                               args.radius_mm, args.step_mm, yaw_deg=yaw_deg,
                               height_m=args.box_height)
        if not target:
            print("ERROR: dense scan found no known_rectangle around the "
                  "annotation", file=sys.stderr)
            return 2
        out = Path(args.out) if args.out else json_path.with_suffix(".target.json")
        out.write_text(json.dumps(target, indent=1), encoding="utf-8")
        cx, cy = target["center_m"][:2]
        print(f"REFINED    x={cx:.4f} y={cy:.4f} yaw={target['yaw_deg']:.2f} "
              f"rms={target['edge_rms_mm']:.2f}mm -> {out}")
        print("\nfeed it to the pick chain:\n"
              f"  grasp_mve.py --stage run --box-target {out}")
        return 0

    seed = {
        "center_m": [x, y, 0.0],
        "yaw_deg": yaw_deg,
        "yaw_source": yaw_src,
        "height_m": args.height,
        "source": "labelme",
        "centre_px": [float(v) for v in centre_px],
        "centre_source": ("labelme point" if centre_pts else
                          "grasp midpoint" if grasp_pts else "quad centroid"),
        "grasp_points_m": (None if grasp_cell is None else
                           [[float(v) for v in p] for p in grasp_cell]),
        "grasp_opening_mm": opening_mm,
        "quad": None if quad is None else {
            "center_m": [float(v) for v in quad_m],
            "yaw_deg": quad_yaw,
            "size_mm": [float(quad_sizes[0] * 1000), float(quad_sizes[1] * 1000)],
        },
        "checks": checks,
    }
    out = Path(args.out) if args.out else json_path.with_suffix(".seed.json")
    out.write_text(json.dumps(seed, indent=1), encoding="utf-8")
    print(f"wrote seed {out}")
    print("\nrefine + pick (runs on the Orin, needs the image there):\n"
          f"  python3 box_target.py --image frame.png "
          f"--expected {x:.4f} {y:.4f} {yaw_deg:.2f} --json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
