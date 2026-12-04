#!/usr/bin/env python3
"""Offline benchmark for tray target sources (no camera, no arm, no DDS).

Runs one or more target sources on the same labelled frames and scores them
against the reference labels written by ``auto_label_keypoints.py``:

* ``production``  - the live top producer (colour contour + plane min-area
  rect + long-axis vote), exactly ``servo_observation.top_observation``;
* ``colour-fit``  - the same colour contour used only as a seed, then the
  known-rectangle two-edge fit refines the pose;
* ``seg-fit``     - a YOLO segmentation mask seeds the same edge fit;
* ``keypoint``    - a YOLO-pose 4-keypoint model predicts the corners directly
  (pose is reported once P2 lands the PnP step).

Every run is offline and ROS-free. The reference labels are detector
measurements, not human clicks, so this bench measures *agreement with the
reference fit* and the failure/time profile; the independent accuracy test is
the cross-session split, whose frames were never used for training.

Example:
    python3 scripts/eval_track.py \
      --labels ~/datasets/tray_pose_20261202/labels.jsonl \
      --sources production,colour-fit,seg-fit,keypoint \
      --seg-weights /opt/jcheng/models/tray_seg_20261202_v2/best.pt \
      --keypoint-weights /opt/jcheng/models/tray_pose_20261202/best.pt \
      --out evidence/eval_track_20261202
"""

from __future__ import annotations

import argparse
import collections
import datetime
import hashlib
import json
import os
import platform
import re
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.cell_frame import (  # noqa: E402
    CellFrameError,
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.known_rectangle import (  # noqa: E402
    RectangleError,
    detect_known_rectangle,
    project_plane_points,
    projection_homography,
)
from jcheng_perception_core.servo_observation import (  # noqa: E402
    ServoObservationError,
    _rect_pose_from_plane,
    _tray_axis_yaw,
    _tray_contours,
    top_observation,
    yaw_from_quaternion,
)
from jcheng_perception_core.track_eval import (  # noqa: E402
    PoseLabel,
    aggregate_scores,
    crop_side_for,
    crop_window,
    map_from_crop,
    score_prediction,
    summarize,
    undistorted_corners,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
LENGTH_M = 0.128
WIDTH_M = 0.086
HEIGHT_M = 0.017
# The live producer's default cell window (cold start, no prior).
PRODUCTION_ROI_CELL = (0.05, -0.15, 0.45, 0.15)
# The sweep moves the tray outside the production window; a seed only needs
# a candidate region, so the proposal sources use the wider window.
SEED_ROI_CELL = (0.05, -0.30, 0.45, 0.30)
# The edge fit around an image-derived seed: a 30 mm move is the tray, not a
# table edge; 1.5 mm edge RMS is the same gate the whole-table search uses.
SEED_FIT = dict(max_shift_m=0.030, max_edge_rms_m=0.0015)
SOURCE_NAMES = ('production', 'colour-fit', 'seg-fit', 'keypoint',
                'keypoint-fit', 'keypoint-crop')


def load_intrinsics(path):
    """Return ``(camera_matrix, distortion)`` from an intrinsics result."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1))


def load_labels(path, splits=None):
    """Load ``labels.jsonl`` and filter by split."""
    labels = []
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            label = PoseLabel.from_dict(json.loads(line))
            if splits and label.split not in splits:
                continue
            labels.append(label)
    return labels


def _roi_mask(image_shape, camera_matrix, cell_from_camera, roi_cell):
    """Return the cell working window as an image mask."""
    import cv2

    homography = projection_homography(
        camera_matrix, cell_from_camera, HEIGHT_M)
    x0, y0, x1, y1 = roi_cell
    window = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    pixels = project_plane_points(window, homography)
    mask = np.zeros(image_shape[:2], np.uint8)
    cv2.fillPoly(mask, [pixels.astype(np.int32)], 255)
    return mask


def _corners_from_pose(center_m, yaw_rad, camera_matrix, cell_from_camera):
    return undistorted_corners(
        center_m, yaw_rad, LENGTH_M, WIDTH_M, HEIGHT_M,
        camera_matrix, cell_from_camera)


def colour_seed(undistorted, camera_matrix, cell_from_camera, roi_cell):
    """Return an image-derived ``(centre_xy, yaw)`` seed from the colour mask.

    The live producer rejects a partial footprint; a seed only needs the
    candidate's centre and a yaw hint, so the footprint window is widened and
    the axis vote resolves the occlusion-induced ambiguity when it can.
    """
    import cv2

    homography = projection_homography(
        camera_matrix, cell_from_camera, HEIGHT_M)
    inverse = np.linalg.inv(homography)
    mask = _roi_mask(undistorted.shape, camera_matrix, cell_from_camera,
                     roi_cell)
    best = None
    for contour in _tray_contours(undistorted, mask):
        try:
            centre, yaw, _ = _rect_pose_from_plane(
                contour, inverse, min_side_m=0.010, max_side_m=0.300)
        except ServoObservationError:
            continue
        score = cv2.contourArea(contour)
        if best is None or score > best[0]:
            best = (score, centre, yaw, contour)
    if best is None:
        raise ServoObservationError('no colour contour seed')
    _, centre, yaw, contour = best
    try:
        yaw = _tray_axis_yaw(
            contour, inverse, image_shape=undistorted.shape,
            known_width_m=WIDTH_M)
    except ServoObservationError:
        pass
    return centre, yaw


def seed_target(seed, undistorted, camera_matrix, cell_from_camera):
    """Refine a seed with the known-rectangle edge fit.

    Returns ``(centre_xy, yaw_rad, target)`` where ``target`` is the core
    ``RectangleTarget``.
    """
    import cv2

    centre, yaw = seed
    grayscale = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
    target = detect_known_rectangle(
        grayscale, camera_matrix, cell_from_camera,
        np.array([centre[0], centre[1], HEIGHT_M]), yaw,
        LENGTH_M, WIDTH_M, HEIGHT_M, **SEED_FIT)
    return np.asarray(target.center_m[:2]), float(target.yaw_rad), target


def target_corners(target, camera_matrix, cell_from_camera):
    """Project a refined rectangle target to undistorted pixels."""
    homography = projection_homography(
        camera_matrix, cell_from_camera, HEIGHT_M)
    return project_plane_points(target.corners_m()[:, :2], homography)


class SegSource:
    """YOLO segmentation mask -> plane seed -> known-rectangle fit."""

    def __init__(self, weights, conf, device, distortion, imgsz=640):
        """Load the model once."""
        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError('ultralytics is not installed') from error
        if not os.path.exists(weights):
            raise RuntimeError('seg weights not found: {}'.format(weights))
        self.model = YOLO(weights, task='segment')
        self.conf = float(conf)
        self.device = str(device)
        self.imgsz = int(imgsz)
        self.distortion = np.asarray(distortion, dtype=np.float64).reshape(
            1, -1)

    def run(self, image, camera_matrix, cell_from_camera):
        """Return ``(corners_px, centre_xy, yaw, target)``."""
        import cv2

        undistorted = cv2.undistort(image, camera_matrix, self.distortion)
        results = self.model.predict(
            image, imgsz=self.imgsz, conf=self.conf, device=self.device,
            verbose=False)
        if not results or results[0].masks is None:
            raise ServoObservationError('no segmentation mask')
        polygons = results[0].masks.xy
        if len(polygons) == 0:
            raise ServoObservationError('no segmentation mask')
        scores = results[0].boxes.conf.cpu().numpy()
        order = np.argsort(scores)[::-1]
        homography = projection_homography(
            camera_matrix, cell_from_camera, HEIGHT_M)
        inverse = np.linalg.inv(homography)
        last_error = 'no usable mask'
        for index in order:
            contour = np.asarray(polygons[index], dtype=np.float64)
            if len(contour) < 8:
                continue
            # The mask is predicted on the raw frame; the fit works in the
            # undistorted frame.
            contour = cv2.undistortPoints(
                contour.reshape(-1, 1, 2), camera_matrix, self.distortion,
                P=camera_matrix).reshape(-1, 2).astype(np.float32)
            try:
                centre, yaw, _ = _rect_pose_from_plane(
                    contour, inverse, min_side_m=0.010, max_side_m=0.300)
            except ServoObservationError as error:
                last_error = str(error)
                continue
            try:
                yaw = _tray_axis_yaw(
                    contour, inverse, image_shape=undistorted.shape,
                    known_width_m=WIDTH_M)
            except ServoObservationError:
                pass
            try:
                centre_xy, yaw, target = seed_target(
                    (centre, yaw), undistorted, camera_matrix,
                    cell_from_camera)
            except RectangleError as error:
                last_error = str(error)
                continue
            return (target_corners(target, camera_matrix, cell_from_camera),
                    centre_xy, yaw, target)
        raise ServoObservationError('mask seed failed the fit: {}'.format(
            last_error))


class KeypointSource:
    """YOLO-pose 4-keypoint model; corners straight from the network.

    An optional second model is trained on fixed-scale ROI crops. It is used
    in a two-stage pass: the full-frame model proposes the tray box, the crop
    model refines the corners on a 2.5x upsampled square.
    """

    def __init__(self, weights, conf, device, crop_weights=None,
                 crop_scale=2.5, crop_min_side=96, crop_max_side=320,
                 crop_size=640):
        """Load the model(s) once."""
        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise RuntimeError('ultralytics is not installed') from error
        if not os.path.exists(weights):
            raise RuntimeError('keypoint weights not found: {}'.format(
                weights))
        self.model = YOLO(weights, task='pose')
        self.crop_model = None
        if crop_weights:
            if not os.path.exists(crop_weights):
                raise RuntimeError('crop weights not found: {}'.format(
                    crop_weights))
            self.crop_model = YOLO(crop_weights, task='pose')
        self.crop_weights = crop_weights
        self.crop_scale = float(crop_scale)
        self.crop_min_side = int(crop_min_side)
        self.crop_max_side = int(crop_max_side)
        self.crop_size = int(crop_size)
        self.conf = float(conf)
        self.device = str(device)

    def _predict(self, image):
        """Return ``(keypoints_raw, boxes)`` for the best detection."""
        results = self.model.predict(
            image, imgsz=640, conf=self.conf, device=self.device,
            verbose=False)
        if not results or results[0].keypoints is None:
            raise ServoObservationError('no keypoints')
        keypoints = results[0].keypoints
        if keypoints.xy is None or len(keypoints.xy) == 0:
            raise ServoObservationError('no keypoints')
        boxes = results[0].boxes
        index = 0
        if boxes is not None and boxes.conf is not None and len(boxes.conf):
            index = int(np.argmax(boxes.conf.cpu().numpy()))
        points = keypoints.xy[index].cpu().numpy()
        if len(points) != 4:
            raise ServoObservationError(
                'expected 4 keypoints, got {}'.format(len(points)))
        box = None
        if boxes is not None and boxes.xyxy is not None and len(boxes.xyxy):
            box = boxes.xyxy[index].cpu().numpy()
        return points, box

    def run(self, image, camera_matrix, distortion):
        """Return the four corners in the undistorted pixel frame."""
        import cv2

        points, _ = self._predict(image)
        return cv2.undistortPoints(
            points.reshape(-1, 1, 2), camera_matrix, distortion,
            P=camera_matrix).reshape(-1, 2)

    def run_crop(self, image, camera_matrix, distortion):
        """Two-stage full-frame box -> ROI crop -> refined corners.

        Returns the four corners in the undistorted pixel frame. The crop is
        resized to ``crop_size`` and the model output is mapped back with the
        same ``crop_window`` the crop dataset used.
        """
        import cv2

        if self.crop_model is None:
            raise ServoObservationError('no crop model')
        _, box = self._predict(image)
        if box is None:
            raise ServoObservationError('no full-frame box')
        side = crop_side_for(
            box[2] - box[0], box[3] - box[1], scale=self.crop_scale,
            min_side_px=self.crop_min_side, max_side_px=self.crop_max_side)
        window = crop_window(
            ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0), side,
            image.shape)
        x0, y0, side = window
        crop = image[y0:y0 + side, x0:x0 + side]
        crop = cv2.resize(crop, (self.crop_size, self.crop_size),
                          interpolation=cv2.INTER_CUBIC)
        results = self.crop_model.predict(
            crop, imgsz=self.crop_size, conf=self.conf, device=self.device,
            verbose=False)
        if not results or results[0].keypoints is None:
            raise ServoObservationError('no crop keypoints')
        keypoints = results[0].keypoints
        if keypoints.xy is None or len(keypoints.xy) == 0:
            raise ServoObservationError('no crop keypoints')
        boxes = results[0].boxes
        index = 0
        if boxes is not None and boxes.conf is not None and len(boxes.conf):
            index = int(np.argmax(boxes.conf.cpu().numpy()))
        points = keypoints.xy[index].cpu().numpy()
        if len(points) != 4:
            raise ServoObservationError(
                'expected 4 crop keypoints, got {}'.format(len(points)))
        points = points * (float(side) / float(self.crop_size))
        points = map_from_crop(points, window)
        return cv2.undistortPoints(
            points.reshape(-1, 1, 2), camera_matrix, distortion,
            P=camera_matrix).reshape(-1, 2)



def run_source(name, image, label, camera_matrix, cell_from_camera, context):
    """Run one source and return its raw result plus timing."""
    start = time.perf_counter()
    if name == 'production':
        observation = top_observation(
            image, camera_matrix=camera_matrix,
            distortion=context['distortion'],
            cell_from_camera=cell_from_camera, height_m=HEIGHT_M,
            roi_cell=PRODUCTION_ROI_CELL)
        yaw = yaw_from_quaternion(observation.orientation_base)
        centre = np.asarray(observation.position_base[:2], dtype=np.float64)
        corners = _corners_from_pose(centre, yaw, camera_matrix,
                                     cell_from_camera)
    elif name == 'colour-fit':
        import cv2

        undistorted = cv2.undistort(
            image, camera_matrix, context['distortion'])
        seed = colour_seed(undistorted, camera_matrix, cell_from_camera,
                           SEED_ROI_CELL)
        centre, yaw, target = seed_target(
            seed, undistorted, camera_matrix, cell_from_camera)
        corners = target_corners(target, camera_matrix, cell_from_camera)
    elif name == 'seg-fit':
        corners, centre, yaw, _ = context['seg'].run(
            image, camera_matrix, cell_from_camera)
    elif name == 'keypoint':
        corners = context['keypoint'].run(
            image, camera_matrix, context['distortion'])
        centre, yaw = None, None
    elif name == 'keypoint-crop':
        corners = context['keypoint'].run_crop(
            image, camera_matrix, context['distortion'])
        centre, yaw = None, None
    elif name == 'keypoint-fit':
        import cv2

        undistorted = cv2.undistort(
            image, camera_matrix, context['distortion'])
        predicted = context['keypoint'].run(
            image, camera_matrix, context['distortion'])
        homography = projection_homography(
            camera_matrix, cell_from_camera, HEIGHT_M)
        inverse = np.linalg.inv(homography)
        seed = _rect_pose_from_plane(
            np.asarray(predicted, dtype=np.float32), inverse,
            min_side_m=0.010, max_side_m=0.300)
        centre, yaw, target = seed_target(
            (seed[0], seed[1]), undistorted, camera_matrix,
            cell_from_camera)
        corners = target_corners(target, camera_matrix, cell_from_camera)
    else:
        raise ValueError('unknown source {}'.format(name))
    elapsed_ms = (time.perf_counter() - start) * 1e3
    return corners, centre, yaw, elapsed_ms


def build_context(args, distortion):
    """Load the optional models once; record why a source is unavailable."""
    context = {'distortion': distortion}
    problems = {}
    if 'seg-fit' in args.sources:
        try:
            context['seg'] = SegSource(args.seg_weights, args.conf,
                                       args.device, distortion,
                                       imgsz=args.seg_imgsz)
        except RuntimeError as error:
            problems['seg-fit'] = str(error)
    keypoint_names = [name for name in ('keypoint', 'keypoint-fit',
                                        'keypoint-crop')
                      if name in args.sources]
    if keypoint_names:
        try:
            context['keypoint'] = KeypointSource(
                args.keypoint_weights, args.conf, args.device,
                crop_weights=(args.keypoint_crop_weights
                              if 'keypoint-crop' in args.sources else None))
        except RuntimeError as error:
            for name in keypoint_names:
                problems[name] = str(error)
        else:
            if 'keypoint-crop' in args.sources and (
                    context['keypoint'].crop_model is None):
                problems['keypoint-crop'] = 'crop model did not load'
    return context, problems


def reason_family(reason):
    """Collapse a failure reason to its numeric-free family.

    ``far edge is not straight (rms 2.1 mm, max 5.3 mm)`` and the same message
    with other numbers are one failure mode, not thirty.
    """
    text = str(reason).split(' (')[0]
    text = re.sub(r'-?\d+(?:\.\d+)?', 'N', text)
    return ' '.join(text.split())


def source_summary(records):
    """Aggregate one source's prediction records."""
    ok = [record for record in records if record['ok']]
    scores = [record['score'] for record in ok]
    summary = {
        'frames': len(records),
        'ok': len(ok),
        'failed': len(records) - len(ok),
        'failure_reasons': dict(collections.Counter(
            reason_family(record.get('reason', ''))
            for record in records if not record['ok'])),
        'time_ms': summarize([record['time_ms'] for record in ok]),
        'score': aggregate_scores(scores),
    }
    return summary


def format_value(summary, key, field, digits=2, scale=1.0):
    """Render one metric from an aggregate summary."""
    section = summary.get(key) or {}
    value = section.get(field)
    if value is None:
        return '-'
    return '{:.{digits}f}'.format(value * scale, digits=digits)


def write_report(path, summaries, split_summaries, labels, label_info,
                 args, environment):
    """Write the markdown comparison table."""
    split_counts = collections.Counter(label.split for label in labels)
    lines = [
        '# Offline tray-target benchmark',
        '',
        'Generated {} by `scripts/eval_track.py`. No camera, arm or DDS was '
        'used.'.format(datetime.datetime.now(datetime.timezone.utc).isoformat(
            timespec='seconds')),
        '',
        '## Inputs',
        '',
        '* labels: `{}` sha256 `{}` ({} frames: {})'.format(
            label_info['name'], label_info['sha256'][:16], len(labels),
            ', '.join(
                '{} {}'.format(key, value)
                for key, value in sorted(split_counts.items()))),
        '* sources: {}'.format(', '.join(args.sources)),
        '* reference labels are known-rectangle detector measurements, not '
        'human clicks; the `production` and `*-fit` rows therefore measure '
        'agreement with that fit, and the cross-session split is the '
        'independent accuracy test.',
        '* corner errors are in the undistorted top-camera frame, symmetry-'
        'invariant, on the label visibility flags.',
        '',
        '## Results',
        '',
        '| source | frames | ok | fail % | corner med px | corner p95 px | '
        'centre med mm | centre p95 mm | yaw med deg | yaw p95 deg | '
        'time p50 ms | time p95 ms |',
        '|---|---|---|---|---|---|---|---|---|---|---|---|',
    ]
    for name in args.sources:
        if name not in summaries:
            continue
        summary = summaries[name]
        if summary.get('unavailable'):
            lines.append('| {} | - | 0 | 100 | - | - | - | - | - | - | - | - |'
                         .format(name))
            continue
        frames = summary['frames']
        fail_pct = (100.0 * summary['failed'] / frames) if frames else 100.0
        lines.append('| {} | {} | {} | {:.0f} | {} | {} | {} | {} | {} | {} | '
                     '{} | {} |'.format(
                         name, frames, summary['ok'], fail_pct,
                         format_value(summary['score'], 'corner_median_px',
                                      'median'),
                         format_value(summary['score'], 'corner_median_px',
                                      'p95'),
                         format_value(summary['score'], 'center_mm', 'median'),
                         format_value(summary['score'], 'center_mm', 'p95'),
                         format_value(summary['score'], 'yaw_deg', 'median'),
                         format_value(summary['score'], 'yaw_deg', 'p95'),
                         format_value(summary, 'time_ms', 'median',
                                      digits=1),
                         format_value(summary, 'time_ms', 'p95', digits=1)))
    if split_summaries:
        lines.extend(['', '## Per split', ''])
        for split in sorted(split_summaries):
            lines.extend([
                '',
                '### {}'.format(split),
                '',
                '| source | frames | ok | corner med px | corner p95 px | '
                'centre med mm | yaw med deg |',
                '|---|---|---|---|---|---|---|',
            ])
            for name in args.sources:
                summary = split_summaries[split].get(name)
                if not summary:
                    continue
                if summary.get('unavailable'):
                    lines.append('| {} | - | 0 | - | - | - | - |'.format(name))
                    continue
                lines.append('| {} | {} | {} | {} | {} | {} | {} |'.format(
                    name, summary['frames'], summary['ok'],
                    format_value(summary['score'], 'corner_median_px',
                                 'median'),
                    format_value(summary['score'], 'corner_median_px', 'p95'),
                    format_value(summary['score'], 'center_mm', 'median'),
                    format_value(summary['score'], 'yaw_deg', 'median')))
    lines.extend(['', '## Failures', ''])
    for name in args.sources:
        summary = summaries.get(name)
        if not summary:
            continue
        if summary.get('unavailable'):
            lines.append('* `{}`: unavailable - {}'.format(
                name, summary['reason']))
            continue
        reasons = summary.get('failure_reasons') or {}
        if not reasons:
            lines.append('* `{}`: no failures'.format(name))
            continue
        lines.append('* `{}`: {}'.format(name, ', '.join(
            '{} x{}'.format(reason, count)
            for reason, count in sorted(reasons.items()))))
    lines.extend([
        '',
        '## Environment',
        '',
        '* python {} on {}'.format(
            platform.python_version(), platform.platform()),
        '* numpy {}'.format(np.__version__),
    ])
    for key, value in environment.items():
        lines.append('* {} {}'.format(key, value))
    lines.append('')
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write('\n'.join(lines))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labels', required=True)
    parser.add_argument('--sources', default=','.join(SOURCE_NAMES))
    parser.add_argument('--split', default='all',
                        help='all, or a comma-separated split list')
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--seg-weights',
                        default='/opt/jcheng/models/tray_seg_20261202_v2/'
                                'best.pt')
    parser.add_argument('--keypoint-weights',
                        default='/opt/jcheng/models/tray_pose_20261202/'
                                'best.pt')
    parser.add_argument('--seg-imgsz', type=int, default=640)
    parser.add_argument('--keypoint-crop-weights',
                        default='/opt/jcheng/models/'
                                'tray_pose_crop_20261202/best.pt')
    parser.add_argument('--crop-scale', type=float, default=2.5)
    parser.add_argument('--crop-min-side', type=int, default=96)
    parser.add_argument('--crop-max-side', type=int, default=320)
    parser.add_argument('--crop-size', type=int, default=640)
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--device', default='0')
    parser.add_argument('--out', required=True)
    parser.add_argument('--limit', type=int, default=0,
                        help='only the first N labels (quick run)')
    parser.add_argument('--overlays', default='',
                        help='optional directory for worst-frame overlays')
    args = parser.parse_args(argv)
    args.sources = [name.strip() for name in args.sources.split(',')
                    if name.strip()]
    unknown = [name for name in args.sources if name not in SOURCE_NAMES]
    if unknown:
        raise SystemExit('unknown sources: {}'.format(unknown))
    splits = None
    if args.split != 'all':
        splits = {name.strip() for name in args.split.split(',')}

    import cv2

    camera_matrix, distortion = load_intrinsics(args.intrinsics)
    try:
        cell_from_camera = transform_between(
            load_cell_frame(args.config), 'cell',
            'camera_color_optical_frame')
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> camera: {}'.format(error))
    labels = load_labels(args.labels, splits)
    if not labels:
        raise SystemExit('no labels selected')
    if args.limit:
        labels = labels[:args.limit]
    context, problems = build_context(args, distortion)
    os.makedirs(args.out, exist_ok=True)
    if args.overlays:
        os.makedirs(args.overlays, exist_ok=True)

    predictions_path = os.path.join(args.out, 'predictions.jsonl')
    records = []
    worst = collections.defaultdict(list)
    with open(predictions_path, 'w', encoding='utf-8') as handle:
        for label in labels:
            image = cv2.imread(label.image)
            if image is None:
                raise SystemExit('cannot read image: {}'.format(label.image))
            for name in args.sources:
                record = {'name': label.name, 'split': label.split,
                          'source': name}
                if name in problems:
                    record.update({'ok': False, 'reason': 'unavailable: '
                                   + problems[name], 'time_ms': 0.0})
                    handle.write(json.dumps(record, sort_keys=True) + '\n')
                    records.append(record)
                    continue
                try:
                    corners, centre, yaw, elapsed_ms = run_source(
                        name, image, label, camera_matrix, cell_from_camera,
                        context)
                    score = score_prediction(label, corners, centre, yaw)
                    record.update({'ok': True, 'time_ms': elapsed_ms,
                                   'score': score})
                    worst[name].append((score['corner_mean_px'], label, corners))
                except Exception as error:  # noqa: BLE001 - bench isolation
                    record.update({'ok': False, 'reason': str(error)[:160],
                                   'time_ms': 0.0})
                handle.write(json.dumps(record, sort_keys=True) + '\n')
                records.append(record)

    summaries = {}
    for name in args.sources:
        if name in problems:
            summaries[name] = {'unavailable': True, 'reason': problems[name]}
            continue
        summaries[name] = source_summary(
            [record for record in records if record['source'] == name])
    split_summaries = {}
    for split in sorted({label.split for label in labels}):
        subset = [record for record in records if record['split'] == split]
        split_summaries[split] = {}
        for name in args.sources:
            if name in problems:
                split_summaries[split][name] = {
                    'unavailable': True, 'reason': problems[name]}
            else:
                split_summaries[split][name] = source_summary(
                    [record for record in subset if record['source'] == name])

    if args.overlays:
        for name, items in worst.items():
            items.sort(key=lambda item: -item[0])
            for rank, (_, label, corners) in enumerate(items[:12]):
                image = cv2.imread(label.image)
                cv2.polylines(image, [label.corners_px.astype(np.int32)],
                              True, (0, 255, 0), 1)
                cv2.polylines(image, [np.asarray(corners).astype(np.int32)],
                              True, (0, 0, 255), 1)
                cv2.putText(image, '{} {}'.format(name, label.name), (6, 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                cv2.imwrite(os.path.join(
                    args.overlays, '{}_{:02d}_{}.png'.format(
                        name, rank, label.name)), image)

    metrics = {
        'created': datetime.datetime.now(
            datetime.timezone.utc).isoformat(timespec='seconds'),
        'labels': {'name': os.path.basename(args.labels),
                   'sha256': file_sha256(args.labels)},
        'splits': sorted(splits) if splits else 'all',
        'sources': args.sources,
        'frames': len(labels),
        'summaries': summaries,
        'split_summaries': split_summaries,
        'unavailable': problems,
        'models': {
            'seg': artifact(args.seg_weights),
            'keypoint': artifact(args.keypoint_weights),
            'keypoint_crop': artifact(args.keypoint_crop_weights),
        },
    }
    with open(os.path.join(args.out, 'metrics.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(metrics, handle, indent=2, sort_keys=True)
    environment = {
        'opencv': cv2.__version__,
        'ultralytics': _module_version('ultralytics'),
        'config': os.path.basename(args.config),
        'intrinsics': os.path.basename(args.intrinsics),
        'seg_weights': _artifact_text(args.seg_weights),
        'keypoint_weights': _artifact_text(args.keypoint_weights),
        'keypoint_crop_weights': _artifact_text(
            args.keypoint_crop_weights),
    }
    write_report(os.path.join(args.out, 'report.md'), summaries,
                 split_summaries, labels, metrics['labels'], args,
                 environment)
    print(json.dumps(metrics['summaries'], indent=2, sort_keys=True,
                     default=str))


def file_sha256(path):
    """Return a file's SHA-256, or ``missing`` when it does not exist."""
    if not path or not os.path.exists(path):
        return 'missing'
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def artifact(path):
    """Return the provenance record for a model or label artifact."""
    return {'name': os.path.basename(path), 'sha256': file_sha256(path)}


def _artifact_text(path):
    """Return ``name (sha256 prefix)`` for the report header."""
    record = artifact(path)
    return '{} (sha256 {})'.format(record['name'], record['sha256'][:16])


def _module_version(name):
    """Return an installed module's version without importing it eagerly."""
    try:
        module = __import__(name)
    except ImportError:
        return 'not installed'
    return str(getattr(module, '__version__', 'unknown'))


if __name__ == '__main__':
    main()
