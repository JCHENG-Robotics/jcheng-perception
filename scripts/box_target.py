#!/usr/bin/env python3
"""Measure the known 128 x 86 mm tray in the cell frame from the top camera.

Two modes:

* **seeded** (``--expected X Y YAW_DEG``): local refinement around an operator
  seed. The two top-face edges that border the table are fitted and
  intersected; the known rectangle then gives the top-face centre and yaw.
* **search** (no ``--expected``): whole-table coarse search. A bird's-eye view
  of the cell plane is correlated with a bank of rotated filled tray
  footprints, the bright candidates are validated, and the surviving
  candidates are refined with the same known-rectangle edge fit. This is what
  lets the chain grasp the tray wherever it was placed, not only at the
  recorded pick pose.

The output JSON is compatible with ``jcheng_system_core.transport.CellTarget``
(``center_m``, ``transform``, ``stamp``) and adds the detection quality fields.

Offline (no device):
    python3 scripts/box_target.py --image evidence/.../top_box_1201.png \
      --expected 0.2094 0.1288 1.48 --json

Offline whole-table search (no seed):
    python3 scripts/box_target.py --image evidence/.../top_live_1201.png --json

Live on a single-camera bench (V4L2):
    python3 scripts/box_target.py --device /dev/video6 --frames 10 --json

On the two-Orbbec cell host do not use ``--device``: the 335L colour can
enumerate as a BA81 raw node (``/dev/video10``) and ``cv2`` returns a mosaic.
Capture with ``scripts/depth_capture.py --serial CP2C8630023G`` and pass the
saved ``color.png`` to ``--image``.

The seed is in cell metres and degrees; ``yaw`` is the tray long-axis yaw in
the cell frame. The tray top is at ``--height`` (default 0.017 m). The camera
image is undistorted with the registered intrinsics before detection. The
stamp is the processing time, not the camera capture time.
"""

import argparse
import dataclasses
import datetime
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.cell_frame import (  # noqa: E402
    CellFrameError,
    apply_view_bias,
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    RectangleError,
    detect_known_rectangle,
    projection_homography,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_FRAME = 'camera_color_optical_frame'
DEFAULT_LENGTH_M = 0.128
DEFAULT_WIDTH_M = 0.086
DEFAULT_HEIGHT_M = 0.017

# Cell-plane search window (x0, y0, x1, y1) in metres. It covers the reachable
# table area in front of the arm; pass --search-region to widen or narrow it.
DEFAULT_SEARCH_REGION = (0.05, -0.30, 0.40, 0.30)
DEFAULT_SEARCH_SCALE_M = 0.001
DEFAULT_YAW_STEP_DEG = 5.0
DEFAULT_SEARCH_MAX_CANDIDATES = 8
DEFAULT_SEARCH_MIN_CONTRAST = 2.0
DEFAULT_SEARCH_MIN_SCORE = 0.2

_SEARCH_MARGIN_M = 0.02
_SEARCH_PEAKS_PER_YAW = 4
_SEARCH_NMS_M = 0.012
_SEARCH_CANDIDATE_NMS_M = 0.015
_SEARCH_RING_M = 0.015
_SEARCH_INSET_M = 0.004
_SEARCH_MIN_INLIERS = 30


@dataclasses.dataclass(frozen=True)
class SearchCandidate:
    """A coarse tray candidate before the edge-fit refinement."""

    score: float
    center_m: tuple[float, float]
    yaw_rad: float
    contrast: float


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, (width, height))``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    resolution = tuple(int(value) for value in payload['resolution'])
    return matrix, distortion, resolution


def _load_camera_transform(path, frame):
    try:
        registry = load_cell_frame(path)
        return transform_between(registry, 'cell', frame)
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> {}: {}'.format(frame, error))


def _image_frames(args):
    import cv2

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit('cannot read image: {}'.format(args.image))
    yield image


def _camera_frames(args):
    import cv2

    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not capture.isOpened():
        raise SystemExit('cannot open {}'.format(args.device))
    try:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        read = 0
        while read < args.frames:
            ok, frame = capture.read()
            if not ok:
                continue
            read += 1
            yield frame
    finally:
        capture.release()


def _bev_grid(camera_matrix, transform, height_m, region, scale_m, shape):
    """Map each bird's-eye-view pixel to the undistorted image.

    Returns ``(map_x, map_y, valid, width, height)``. ``valid`` is True where
    the mapped pixel is inside the source image; the cell-plane search must
    not use camera background.
    """
    x0, y0, x1, y1 = (float(value) for value in region)
    width = int(round((x1 - x0) / scale_m))
    height = int(round((y1 - y0) / scale_m))
    if width < 2 or height < 2:
        raise RectangleError('search region is too small for the scale')
    homography = projection_homography(camera_matrix, transform, height_m)
    cell_from_bev = np.array([
        [scale_m, 0.0, x0],
        [0.0, scale_m, y0],
        [0.0, 0.0, 1.0],
    ])
    image_from_bev = homography @ cell_from_bev
    u, v = np.meshgrid(
        np.arange(width, dtype=np.float64),
        np.arange(height, dtype=np.float64))
    homogeneous = np.stack([u, v, np.ones_like(u)], axis=-1)
    mapped = homogeneous @ image_from_bev.T
    depth = mapped[..., 2]
    if np.any(np.abs(depth) < 1e-12):
        raise RectangleError('search region crosses the camera plane')
    map_x = mapped[..., 0] / depth
    map_y = mapped[..., 1] / depth
    source_height, source_width = shape[:2]
    valid = (
        np.isfinite(map_x) & np.isfinite(map_y)
        & (map_x >= 0.0) & (map_x < source_width)
        & (map_y >= 0.0) & (map_y < source_height))
    return map_x, map_y, valid, width, height


def _template_bank(length_m, width_m, scale_m, yaw_step_deg):
    """Return ``[(yaw_rad, filled_template, half_length_px, half_width_px, pad)]``.

    The template is the filled top-face footprint, not an outline: the tray is
    a low-contrast bright patch and the interior brightness is a more stable
    cue than the rim gradient.
    """
    import cv2

    half_l = length_m / 2.0 / scale_m
    half_w = width_m / 2.0 / scale_m
    pad = 2 * int(round(max(half_l, half_w) + _SEARCH_MARGIN_M / scale_m)) + 1
    center = pad // 2
    step = math.radians(float(yaw_step_deg))
    bank = []
    yaw = 0.0
    while yaw < math.pi:
        template = np.zeros((pad, pad), dtype=np.float32)
        cosine, sine = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[cosine, -sine], [sine, cosine]])
        corners = np.array([
            [-half_l, -half_w], [half_l, -half_w],
            [half_l, half_w], [-half_l, half_w],
        ])
        pixels = (corners @ rotation.T + center).astype(np.int32)
        cv2.fillPoly(template, [pixels], 1.0)
        bank.append((yaw, template, half_l, half_w, pad))
        yaw += step
    if not bank:
        raise RectangleError('yaw step must be positive')
    return bank


def _rectangle_mask(shape, center_xy, yaw_rad, half_l, half_w, inset_px):
    """Return a boolean mask of one rotated rectangle in BEV pixels."""
    import cv2

    mask = np.zeros(shape, dtype=np.uint8)
    cosine, sine = math.cos(yaw_rad), math.sin(yaw_rad)
    rotation = np.array([[cosine, -sine], [sine, cosine]])
    corners = np.array([
        [-half_l + inset_px, -half_w + inset_px],
        [half_l - inset_px, -half_w + inset_px],
        [half_l - inset_px, half_w - inset_px],
        [-half_l + inset_px, half_w - inset_px],
    ])
    pixels = (corners @ rotation.T + np.asarray(center_xy)).astype(np.int32)
    cv2.fillPoly(mask, [pixels], 1)
    return mask > 0


def _search_candidates(
    gray,
    camera_matrix,
    transform,
    length_m,
    width_m,
    height_m,
    *,
    region,
    scale_m,
    yaw_step_deg,
    min_score,
    min_contrast,
    max_candidates,
):
    """Find bright filled-tray candidates in the cell-plane BEV."""
    import cv2

    map_x, map_y, valid, width, height = _bev_grid(
        camera_matrix, transform, height_m, region, scale_m, gray.shape)
    bev = cv2.remap(
        gray, map_x.astype(np.float32), map_y.astype(np.float32),
        cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    bev = bev.astype(np.float32)
    bev[~valid] = 0.0
    blurred = cv2.GaussianBlur(bev, (5, 5), 1.2)

    bank = _template_bank(length_m, width_m, scale_m, yaw_step_deg)
    _, _, half_l, half_w, pad = bank[0]
    footprint = cv2.erode(
        valid.astype(np.uint8), np.ones((pad, pad), dtype=np.uint8),
        anchor=(pad // 2, pad // 2)) > 0
    suppress_px = max(3, int(round(_SEARCH_NMS_M / scale_m)))
    peaks = []
    for yaw, template, _, _, _ in bank:
        correlation = cv2.matchTemplate(
            blurred, template, cv2.TM_CCOEFF_NORMED)
        for _ in range(_SEARCH_PEAKS_PER_YAW):
            _, score, _, location = cv2.minMaxLoc(correlation)
            if not math.isfinite(score) or score < min_score:
                break
            py, px = location[1], location[0]
            if footprint[py + pad // 2, px + pad // 2]:
                peaks.append((
                    float(score), yaw,
                    (px + pad // 2) * scale_m + float(region[0]),
                    (py + pad // 2) * scale_m + float(region[1])))
            correlation[
                max(0, py - suppress_px):py + suppress_px + 1,
                max(0, px - suppress_px):px + suppress_px + 1] = -1.0
    peaks.sort(key=lambda value: value[0], reverse=True)

    inset_px = max(1.0, _SEARCH_INSET_M / scale_m)
    ring_px = max(3, int(round(_SEARCH_RING_M / scale_m)))
    ring_kernel = np.ones((ring_px, ring_px), dtype=np.uint8)
    candidates = []
    for score, yaw, center_x, center_y in peaks:
        if len(candidates) >= max_candidates:
            break
        center_px = (
            (center_x - float(region[0])) / scale_m,
            (center_y - float(region[1])) / scale_m)
        if not (0 <= center_px[0] < width and 0 <= center_px[1] < height):
            continue
        mask = _rectangle_mask(
            bev.shape, center_px, yaw, half_l, half_w, inset_px)
        if int(mask.sum()) < 100:
            continue
        inside = float(bev[mask].mean())
        ring = cv2.dilate(mask.astype(np.uint8), ring_kernel) > 0
        ring &= ~mask
        outside = float(bev[ring].mean()) if np.any(ring) else 0.0
        contrast = inside - outside
        if contrast < min_contrast:
            continue
        if any(
            math.hypot(center_x - other.center_m[0],
                       center_y - other.center_m[1]) < _SEARCH_CANDIDATE_NMS_M
            for other in candidates):
            continue
        candidates.append(SearchCandidate(
            score=score, center_m=(center_x, center_y), yaw_rad=yaw,
            contrast=contrast))
    if not candidates:
        raise RectangleError(
            'no bright known-rectangle candidate in the search region')
    return candidates


def search_known_rectangle(
    gray,
    camera_matrix,
    transform,
    length_m,
    width_m,
    height_m,
    *,
    region=DEFAULT_SEARCH_REGION,
    scale_m=DEFAULT_SEARCH_SCALE_M,
    yaw_step_deg=DEFAULT_YAW_STEP_DEG,
    max_candidates=DEFAULT_SEARCH_MAX_CANDIDATES,
    min_contrast=DEFAULT_SEARCH_MIN_CONTRAST,
    min_score=DEFAULT_SEARCH_MIN_SCORE,
    detect_kwargs=None,
):
    """Find and refine the tray without an operator seed.

    Candidates are the filled-footprint correlation peaks, highest score
    first. A low-contrast top face can bias the filled-template orientation,
    so each candidate gets a small seed-yaw sweep. Every candidate's first
    successful fit is considered; the search-level gates reject a weak fit
    (worst edge RMS above 1.5 mm, or fewer than 30 inliers on either edge) and
    the highest filled-footprint score wins, with edge RMS and inlier count as
    tie-breakers. This is what keeps a crisp but wrong table/reflection
    rectangle from outranking the tray.

    Returns ``(RectangleTarget, SearchCandidate)``. The candidate is the
    effective seed (centre and swept yaw) the edge fit used, so a caller can
    report how far the refinement had to move. Raises
    :class:`RectangleError` when no candidate passes the brightness filter and
    the known-rectangle gates.
    """
    if scale_m <= 0.0:
        raise RectangleError('search scale must be positive')
    if yaw_step_deg <= 0.0 or yaw_step_deg > 90.0:
        raise RectangleError('yaw step must be in (0, 90] degrees')
    if max_candidates < 1:
        raise RectangleError('max candidates must be positive')
    candidates = _search_candidates(
        gray, camera_matrix, transform, length_m, width_m, height_m,
        region=region, scale_m=scale_m, yaw_step_deg=yaw_step_deg,
        min_score=min_score, min_contrast=min_contrast,
        max_candidates=max_candidates)
    kwargs = dict(detect_kwargs or {})
    kwargs.setdefault('max_shift_m', 0.030)
    # The tray top face is a crisp rectangle when visible; a weak fit is a
    # table/reflection false positive, not a grasp target.
    kwargs.setdefault('max_edge_rms_m', 0.0015)
    best = None
    for candidate in candidates:
        for offset_deg in (0.0, -10.0, 10.0, -20.0, 20.0, -30.0, 30.0):
            seed_yaw = candidate.yaw_rad + math.radians(offset_deg)
            try:
                result = detect_known_rectangle(
                    gray, camera_matrix, transform, candidate.center_m,
                    seed_yaw, length_m, width_m, height_m, **kwargs)
            except RectangleError:
                continue
            if min(edge.inliers for edge in result.edges) < _SEARCH_MIN_INLIERS:
                # One short edge is a partial/table fit, not the tray.
                continue
            effective = SearchCandidate(
                score=candidate.score, center_m=candidate.center_m,
                yaw_rad=seed_yaw, contrast=candidate.contrast)
            key = (
                -candidate.score,
                max(edge.rms_m for edge in result.edges),
                -min(edge.inliers for edge in result.edges),
            )
            if best is None or key < best[0]:
                best = (key, result, effective)
            break
    if best is None:
        raise RectangleError(
            'no candidate passed the known-rectangle gates')
    return best[1], best[2]


def _result_summary(measurements, resolution, mode):
    """Build the JSON summary from ``(result, seed_xy, seed_yaw, score)``."""
    results = [measurement[0] for measurement in measurements]
    centres = np.array([result.center_m for result in results])
    middle = np.median(centres, axis=0)
    spreads = np.linalg.norm(centres - middle, axis=1) * 1e3
    best_index = min(
        range(len(results)),
        key=lambda index: max(edge.max_m for edge in results[index].edges))
    best, seed_xy, seed_yaw, score = measurements[best_index]
    payload = {
        'frame_id': 'known_rectangle',
        'center_m': best.center_m.tolist(),
        'transform': best.transform.tolist(),
        'yaw_deg': float(np.degrees(best.yaw_rad)),
        'dimensions_m': [best.length_m, best.width_m],
        'height_m': best.height_m,
        'samples': len(results),
        'spread_p95_mm': float(np.percentile(spreads, 95)),
        'spread_max_mm': float(spreads.max()),
        'reprojection_rms_px': float(best.reprojection_rms_px),
        'edge_rms_mm': float(max(edge.rms_m for edge in best.edges) * 1e3),
        'edge_max_mm': float(max(edge.max_m for edge in best.edges) * 1e3),
        'inliers': [edge.inliers for edge in best.edges],
        'seed_m': [float(seed_xy[0]), float(seed_xy[1])],
        'seed_yaw_deg': float(
            ((math.degrees(seed_yaw) + 90.0) % 180.0) - 90.0),
        'seed_shift_mm': float(best.seed_shift_m * 1e3),
        'seed_yaw_shift_deg': float(np.degrees(best.seed_yaw_shift_rad)),
        'mode': mode,
        'search_score': None if score is None else float(score),
        'resolution': list(resolution),
        'stamp': datetime.datetime.now(datetime.timezone.utc).isoformat(),
    }
    return payload


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', help='offline image file')
    source.add_argument(
        '--device',
        help='single-camera V4L2 device, e.g. /dev/video6; on the two-Orbbec '
             'host capture with depth_capture.py --serial and use --image')
    parser.add_argument('--frames', type=int, default=10,
                        help='live frames to measure (default 10)')
    parser.add_argument('--expected', nargs=3, type=float, default=None,
                        metavar=('X', 'Y', 'YAW_DEG'),
                        help='operator seed in the cell frame; omit for a '
                             'whole-table search')
    parser.add_argument('--length', type=float, default=DEFAULT_LENGTH_M)
    parser.add_argument('--width', type=float, default=DEFAULT_WIDTH_M)
    parser.add_argument('--height', type=float, default=DEFAULT_HEIGHT_M)
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--samples', type=int, default=64)
    parser.add_argument(
        '--search-region', nargs=4, type=float,
        default=list(DEFAULT_SEARCH_REGION),
        metavar=('X0', 'Y0', 'X1', 'Y1'),
        help='cell-plane search window in metres (default %(default)s)')
    parser.add_argument(
        '--search-scale-mm', type=float,
        default=DEFAULT_SEARCH_SCALE_M * 1e3,
        help='BEV resolution in millimetres per pixel (default %(default)s)')
    parser.add_argument('--yaw-step-deg', type=float,
                        default=DEFAULT_YAW_STEP_DEG,
                        help='coarse yaw step in degrees (default %(default)s)')
    parser.add_argument('--search-max-candidates', type=int,
                        default=DEFAULT_SEARCH_MAX_CANDIDATES)
    parser.add_argument('--search-min-contrast', type=float,
                        default=DEFAULT_SEARCH_MIN_CONTRAST)
    parser.add_argument('--search-min-score', type=float,
                        default=DEFAULT_SEARCH_MIN_SCORE)
    parser.add_argument(
        '--no-view-bias', action='store_true',
        help='emit the raw detector pose without the registered view_bias '
             '(calibration and evidence reproduction only)')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)

    if args.frames < 1:
        parser.error('--frames must be positive')
    if args.length <= 0 or args.width <= 0:
        parser.error('--length and --width must be positive')
    if args.height < 0:
        parser.error('--height must be non-negative')
    search = args.expected is None
    if search:
        x0, y0, x1, y1 = args.search_region
        if x1 <= x0 or y1 <= y0:
            parser.error('--search-region must have X0 < X1 and Y0 < Y1')
        if args.search_scale_mm <= 0:
            parser.error('--search-scale-mm must be positive')
        if not 0 < args.yaw_step_deg <= 90:
            parser.error('--yaw-step-deg must be in (0, 90]')
        if args.search_max_candidates < 1:
            parser.error('--search-max-candidates must be positive')
        if args.search_min_contrast < 0:
            parser.error('--search-min-contrast must be non-negative')
        if not 0 <= args.search_min_score <= 1:
            parser.error('--search-min-score must be in [0, 1]')

    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    transform = _load_camera_transform(args.config, args.frame)
    detect_kwargs = dict(search_px=args.search_px, samples=args.samples)
    search_kwargs = dict(
        region=tuple(args.search_region),
        scale_m=args.search_scale_mm * 1e-3,
        yaw_step_deg=args.yaw_step_deg,
        max_candidates=args.search_max_candidates,
        min_contrast=args.search_min_contrast,
        min_score=args.search_min_score,
        detect_kwargs=detect_kwargs,
    )

    import cv2

    frames = _image_frames(args) if args.image else _camera_frames(args)
    measurements = []
    previous = None
    for frame in frames:
        if (frame.shape[1], frame.shape[0]) != resolution:
            print('frame is {}x{}, intrinsics are {}x{}'.format(
                frame.shape[1], frame.shape[0], *resolution), file=sys.stderr)
            return 1
        undistorted = cv2.undistort(frame, camera_matrix, distortion)
        gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
        try:
            if args.expected is not None:
                seed_xy = (args.expected[0], args.expected[1])
                seed_yaw = math.radians(args.expected[2])
                result = detect_known_rectangle(
                    gray, camera_matrix, transform, seed_xy, seed_yaw,
                    args.length, args.width, args.height, **detect_kwargs)
                score = None
            elif previous is None:
                result, candidate = search_known_rectangle(
                    gray, camera_matrix, transform, args.length, args.width,
                    args.height, **search_kwargs)
                seed_xy = candidate.center_m
                seed_yaw = candidate.yaw_rad
                score = candidate.score
            else:
                try:
                    seed_xy = (float(previous.center_m[0]),
                               float(previous.center_m[1]))
                    seed_yaw = float(previous.yaw_rad)
                    result = detect_known_rectangle(
                        gray, camera_matrix, transform, seed_xy, seed_yaw,
                        args.length, args.width, args.height, **detect_kwargs)
                    score = None
                except RectangleError:
                    result, candidate = search_known_rectangle(
                        gray, camera_matrix, transform, args.length, args.width,
                        args.height, **search_kwargs)
                    seed_xy = candidate.center_m
                    seed_yaw = candidate.yaw_rad
                    score = candidate.score
        except RectangleError as error:
            print('skipping frame: {}'.format(error), file=sys.stderr)
            continue
        measurements.append((result, seed_xy, seed_yaw, score))
        previous = result
    if not measurements:
        print('no frame produced a known-rectangle measurement',
              file=sys.stderr)
        return 1

    summary = _result_summary(
        measurements, resolution, 'seeded' if args.expected is not None
        else 'search')
    if not args.no_view_bias:
        summary = apply_view_bias(
            load_cell_frame(args.config), args.frame, summary)
    if args.json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        print('tray centre (cell, m): {}'.format(
            ', '.join('{:.4f}'.format(value)
                      for value in summary['center_m'])))
        print('yaw: {:.2f} deg  spread p95 {:.2f} mm  samples {}'.format(
            summary['yaw_deg'], summary['spread_p95_mm'],
            summary['samples']))
        print('edge rms {:.2f} mm / max {:.2f} mm  reprojection {:.2f} px'.format(
            summary['edge_rms_mm'], summary['edge_max_mm'],
            summary['reprojection_rms_px']))
        print('seed shift {:.2f} mm / {:.2f} deg  mode {}'.format(
            summary['seed_shift_mm'], summary['seed_yaw_shift_deg'],
            summary['mode']))
        if summary['search_score'] is not None:
            print('search score {:.2f}  coarse seed ({:.4f}, {:.4f}) '
                  '{:.2f} deg'.format(
                      summary['search_score'],
                      summary['seed_m'][0], summary['seed_m'][1],
                      summary['seed_yaw_deg']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
