#!/usr/bin/env python3
"""Build 4-corner keypoint labels for the tray from known-rectangle fits.

The sweep labels are detector measurements, not human clicks: each accepted
frame is the known-rectangle edge fit from ``sweep_detections`` that already
passed its own search gates. This script adds the quality gates the keypoint
model needs (edge RMS, reprojection, inliers, tray-white fraction), derives
the four corners in the undistorted and the raw pixel frame, marks occluded
corners invisible, and writes:

* ``labels.jsonl``   one record per accepted frame (reference labels);
* ``images/`` + ``labels/`` in YOLO-pose layout (``kpt_shape: [4, 3]``);
* ``review/`` contact sheets and a worst-first review list for the manual
  correction pass (the 10-20% of frames that need it).

The 9 original session frames are the cross-session test split and are never
used for training. Model weights and this dataset stay outside the repository.

Example:
    python3 scripts/auto_label_keypoints.py \
      --frames ~/yolo-session-20261201/tray_sweep_20261202 \
      --detections ~/yolo-session-20261201/sweep_detections \
      --raw-root ~/yolo-session-20261201/dataset_raw \
      --test-names 20261201_tray_prior,check_frame \
      --test-detections ~/yolo-session-20261201/detector_runs \
      --out ~/datasets/tray_pose_20261202
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import json
import math
import os
import shutil
import sys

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
    rectangle_corners,
)
from jcheng_perception_core.track_eval import (  # noqa: E402
    PoseLabel,
    undistorted_corners,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_LENGTH_M = 0.128
DEFAULT_WIDTH_M = 0.086
DEFAULT_HEIGHT_M = 0.017
DEFAULT_SPLIT_INDEX = 120
# Same cross-session split the segmentation dataset used, so the pose and mask
# models are compared on identical frames.
DEFAULT_TEST_NAMES = (
    '20261201_tray_prior', '20261201_tray_reagent', '20261201_tray_retry',
    '20261201_tray_retry2', 'check_after_sag', 'check_frame',
    'check_motion', 'check_tray_upright', 'yolo_session_start_1201')


def load_intrinsics(path):
    """Return ``(camera_matrix, distortion)`` from an intrinsics result."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1))


def cell_transform(path, frame='camera_color_optical_frame'):
    """Return the cell-from-camera transform for the top camera."""
    try:
        return transform_between(load_cell_frame(path), 'cell', frame)
    except CellFrameError as error:
        raise SystemExit('cannot compose cell -> {}: {}'.format(frame, error))


def raw_corners(center_m, yaw_rad, length_m, width_m, height_m,
                camera_matrix, distortion, cell_from_camera):
    """Project a tray pose to the raw (distorted) camera pixels.

    ``undistorted_corners`` projects through the cell-plane homography, which
    assumes an undistorted image. Training images are raw frames, so the YOLO
    labels need the distortion applied.
    """
    import cv2

    plane = rectangle_corners(
        np.asarray(center_m, dtype=np.float64).reshape(3), float(yaw_rad),
        float(length_m), float(width_m))
    points = np.column_stack(
        [plane, np.full(len(plane), float(height_m)), np.ones(len(plane))])
    camera_from_cell = np.linalg.inv(
        np.asarray(cell_from_camera, dtype=np.float64))
    camera_points = (points @ camera_from_cell.T)[:, :3]
    projected, _ = cv2.projectPoints(
        camera_points.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
        np.asarray(camera_matrix, dtype=np.float64),
        np.asarray(distortion, dtype=np.float64).reshape(1, -1))
    return projected.reshape(-1, 2)


def tray_mask(image):
    """Return the bluish-white tray mask used by the live top producer."""
    import cv2

    b, g, r = [image[:, :, index].astype(np.int16) for index in range(3)]
    mask = ((b > 160) & ((b - r) > 8) & ((b - r) < 35) & (b >= g - 10))
    mask = mask.astype(np.uint8) * 255
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))


def white_fraction(image, corners_px):
    """Fraction of tray-ish pixels inside the projected top-face polygon."""
    import cv2

    mask = np.zeros(image.shape[:2], np.uint8)
    cv2.fillPoly(mask, [np.asarray(corners_px, dtype=np.int32)], 255)
    inside = mask > 0
    if not np.any(inside):
        return 0.0
    return float((tray_mask(image)[inside] > 0).mean())


def corner_tray_fraction(image, corners_px, center_px):
    """Return the tray-mask fraction just inside each corner.

    The tray is a clear shell with a white grid insert, so the exact corner
    pixel is often clear plastic, not white. The probe is shifted a few pixels
    towards the tray centre and its 5x5 patch is measured. A low fraction is a
    *review hint* (the gripper or a shadow may cover the corner), not a
    visibility decision: the label still describes the geometric rectangle,
    and the model is trained to predict all four corners.
    """
    mask = tray_mask(image)
    height, width = mask.shape[:2]
    centre = np.asarray(center_px, dtype=np.float64)
    fractions = []
    radius = 2
    offset = 5.0
    for corner in np.asarray(corners_px, dtype=np.float64):
        vector = centre - corner
        norm = float(np.linalg.norm(vector))
        probe = corner + (vector / norm * offset if norm > 1e-6 else 0.0)
        x, y = int(round(probe[0])), int(round(probe[1]))
        if not (0 <= x < width and 0 <= y < height):
            fractions.append(0.0)
            continue
        x0, x1 = max(0, x - radius), min(width, x + radius + 1)
        y0, y1 = max(0, y - radius), min(height, y + radius + 1)
        patch = mask[y0:y1, x0:x1]
        fractions.append(float(patch.mean() / 255.0) if patch.size else 0.0)
    return tuple(fractions)


def quality_gate(detection, args):
    """Return ``(ok, reason)`` for one reference detection."""
    edge_rms = float(detection.get('edge_rms_mm', 99.0))
    reprojection = float(detection.get('reprojection_rms_px', 99.0))
    inliers = [int(value) for value in detection.get('inliers', [0, 0])]
    if not np.isfinite(edge_rms) or not np.isfinite(reprojection):
        return False, 'non-finite quality'
    if edge_rms > args.max_edge_rms_mm:
        return False, 'edge rms {:.2f} mm'.format(edge_rms)
    if edge_rms < args.min_edge_rms_mm:
        # Optional floor. A zero-RMS fit is not a failure by itself: a seed
        # edge parallel to the true edge finds a constant offset and the
        # back-projected samples stay exactly collinear.
        return False, 'edge rms floor {:.2f} mm'.format(edge_rms)
    if reprojection > args.max_reproj_px:
        return False, 'reprojection {:.2f} px'.format(reprojection)
    if min(inliers) < args.min_inliers:
        return False, 'inliers {}'.format(inliers)
    if detection.get('dimensions_m') is not None:
        dimensions = [float(value) for value in detection['dimensions_m']]
        if (abs(dimensions[0] - args.length_m) > 1e-4
                or abs(dimensions[1] - args.width_m) > 1e-4):
            return False, 'dimensions {}'.format(dimensions)
    return True, 'ok'


def build_label(name, split, image_path, detection, args, camera_matrix,
                distortion, cell_from_camera):
    """Return ``(PoseLabel, white_fraction, reason)`` for one detection."""
    import cv2

    image = cv2.imread(image_path)
    if image is None:
        raise SystemExit('cannot read image: {}'.format(image_path))
    if image.shape[1] != 640 or image.shape[0] != 480:
        raise SystemExit('unexpected resolution for {}: {}'.format(
            name, image.shape))
    centre = np.asarray(detection['center_m'], dtype=np.float64)
    yaw = math.radians(float(detection['yaw_deg']))
    corners = undistorted_corners(
        centre, yaw, args.length_m, args.width_m, args.height_m,
        camera_matrix, cell_from_camera)
    fraction = white_fraction(image, corners)
    if fraction < args.min_white_fraction:
        return None, fraction, 'tray fraction {:.2f}'.format(fraction)
    centre_px = corners.mean(axis=0)
    context = corner_tray_fraction(image, corners, centre_px)
    label = PoseLabel(
        name=name,
        split=split,
        center_m=centre,
        yaw_rad=yaw,
        corners_px=corners,
        length_m=args.length_m,
        width_m=args.width_m,
        height_m=args.height_m,
        source='known_rectangle_{}'.format(detection.get('mode', 'search')),
        # The known rectangle gives all four corners even where the clear rim
        # or the gripper hides one; the model learns the full top face.
        visible=(True, True, True, True),
        image=os.path.abspath(image_path),
        quality={
            'edge_rms_mm': float(detection.get('edge_rms_mm', 0.0)),
            'edge_max_mm': float(detection.get('edge_max_mm', 0.0)),
            'reprojection_rms_px': float(
                detection.get('reprojection_rms_px', 0.0)),
            'inliers': [int(value) for value in detection.get(
                'inliers', [0, 0])],
            'white_fraction': fraction,
            'corner_tray_fraction': list(context),
            'seed_shift_mm': float(detection.get('seed_shift_mm', 0.0)),
            'search_score': detection.get('search_score'),
        },
    )
    return label, fraction, 'ok'


def canonical_corner_order(pixels):
    """Return corner indices in a stable image-space order.

    The tray is visually four-fold symmetric (the white grid has no marked
    corner), so an object-frame corner id is not observable in an image. The
    order used for training starts at the top-most corner and runs clockwise;
    PnP tries the eight rectangle symmetries anyway, so the identity of the
    first corner carries no meaning.
    """
    points = np.asarray(pixels, dtype=np.float64)
    centre = points.mean(axis=0)
    angles = np.arctan2(points[:, 1] - centre[1], points[:, 0] - centre[0])
    # Distance of each corner's bearing from "up" (image -y).
    up = (angles + math.pi / 2.0 + math.pi) % (2.0 * math.pi) - math.pi
    anchor = int(np.argmin(np.abs(up)))
    offsets = (angles - angles[anchor]) % (2.0 * math.pi)
    return tuple(int(index) for index in np.argsort(offsets))


def yolo_pose_line(label, raw_pixels, width, height):
    """Return one YOLO-pose label line for a tray label."""
    pixels = np.asarray(raw_pixels, dtype=np.float64)
    pixels[:, 0] = np.clip(pixels[:, 0], 0.0, width - 1.0)
    pixels[:, 1] = np.clip(pixels[:, 1], 0.0, height - 1.0)
    x0, y0 = pixels.min(axis=0)
    x1, y1 = pixels.max(axis=0)
    centre_x, centre_y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    fields = ['0', '{:.6f}'.format(centre_x / width),
              '{:.6f}'.format(centre_y / height),
              '{:.6f}'.format((x1 - x0) / width),
              '{:.6f}'.format((y1 - y0) / height)]
    order = canonical_corner_order(pixels)
    for index in order:
        x, y = pixels[index]
        visible = label.visible[index]
        fields.extend([
            '{:.6f}'.format(x / width),
            '{:.6f}'.format(y / height),
            '2' if visible else '0',
        ])
    return ' '.join(fields)


def write_image_and_label(out, label, image_path, raw_pixels, width, height):
    """Copy the image and write its YOLO-pose label into the split dirs."""
    image_dir = os.path.join(out, 'images', label.split)
    label_dir = os.path.join(out, 'labels', label.split)
    os.makedirs(image_dir, exist_ok=True)
    os.makedirs(label_dir, exist_ok=True)
    shutil.copyfile(image_path, os.path.join(image_dir, label.name + '.png'))
    with open(os.path.join(label_dir, label.name + '.txt'), 'w',
              encoding='utf-8') as handle:
        handle.write(yolo_pose_line(label, raw_pixels, width, height) + '\n')


def contact_sheet(records, images, out_path, tile_width=320, columns=4):
    """Draw a numbered review sheet with the four labelled corners."""
    import cv2

    if not records:
        return
    tile_height = int(tile_width * 3 / 4)
    rows = (len(records) + columns - 1) // columns
    sheet = np.full((rows * tile_height, columns * tile_width, 3), 30,
                    np.uint8)
    for index, record in enumerate(records):
        image = cv2.resize(images[record.name], (tile_width, tile_height))
        scale_x = tile_width / 640.0
        scale_y = tile_height / 480.0
        pixels = np.asarray(record.corners_px, dtype=np.float64) * (
            scale_x, scale_y)
        polygon = pixels.astype(np.int32)
        cv2.polylines(image, [polygon], True, (0, 0, 255), 1, cv2.LINE_AA)
        for corner, visible in zip(polygon, record.visible):
            colour = (0, 255, 0) if visible else (0, 165, 255)
            cv2.circle(image, tuple(int(value) for value in corner), 3,
                       colour, -1)
        quality = record.quality
        caption = '{}  rms {:.2f}mm  rep {:.2f}px'.format(
            record.name, quality.get('edge_rms_mm', 0.0),
            quality.get('reprojection_rms_px', 0.0))
        cv2.putText(image, str(index), (6, 18), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(image, caption, (6, tile_height - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1,
                    cv2.LINE_AA)
        row, column = divmod(index, columns)
        sheet[row * tile_height:(row + 1) * tile_height,
              column * tile_width:(column + 1) * tile_width] = image
    cv2.imwrite(out_path, sheet)


def write_dataset_yaml(out):
    """Write the Ultralytics pose dataset descriptor."""
    with open(os.path.join(out, 'data.yaml'), 'w', encoding='utf-8') as handle:
        handle.write('path: {}\n'.format(os.path.abspath(out)))
        handle.write('train: images/train\n')
        handle.write('val: images/val\n')
        handle.write('test: images/test\n')
        handle.write('names:\n  0: tray\n')
        handle.write('kpt_shape: [4, 3]\n')


def sha256(path):
    """Return the SHA-256 of a file."""
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', required=True,
                        help='sweep frame directory (frame_*.png)')
    parser.add_argument('--detections', required=True,
                        help='per-frame known-rectangle JSON directory')
    parser.add_argument('--raw-root', required=True,
                        help='root of the cross-session raw frames')
    parser.add_argument('--test-names', default=','.join(DEFAULT_TEST_NAMES))
    parser.add_argument('--test-detections', required=True,
                        help='per-name known-rectangle JSON directory')
    parser.add_argument('--out', required=True, help='output dataset root')
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--split-index', type=int,
                        default=DEFAULT_SPLIT_INDEX)
    parser.add_argument('--length', type=float, default=DEFAULT_LENGTH_M)
    parser.add_argument('--width', type=float, default=DEFAULT_WIDTH_M)
    parser.add_argument('--height', type=float, default=DEFAULT_HEIGHT_M)
    parser.add_argument('--max-edge-rms-mm', type=float, default=2.0)
    parser.add_argument('--min-edge-rms-mm', type=float, default=0.0)
    parser.add_argument('--max-reproj-px', type=float, default=1.5)
    parser.add_argument('--min-inliers', type=int, default=30)
    parser.add_argument('--min-white-fraction', type=float, default=0.5)
    parser.add_argument('--no-images', action='store_true',
                        help='write labels only (no image copies)')
    parser.add_argument('--review-tiles', type=int, default=12,
                        help='tiles per contact sheet')
    args = parser.parse_args(argv)
    args.length_m = args.length
    args.width_m = args.width
    args.height_m = args.height

    import cv2

    camera_matrix, distortion = load_intrinsics(args.intrinsics)
    cell_from_camera = cell_transform(args.config)
    os.makedirs(args.out, exist_ok=True)

    records = []
    skipped = {}
    images = {}
    frames = sorted(glob.glob(os.path.join(args.frames, 'frame_*.png')))
    for path in frames:
        name = os.path.basename(path)[:-4]
        index = int(name.split('_')[1])
        split = 'train' if index < args.split_index else 'val'
        detection_path = os.path.join(args.detections, name + '.json')
        if (not os.path.exists(detection_path)
                or os.path.getsize(detection_path) == 0):
            skipped['no detection'] = skipped.get('no detection', 0) + 1
            continue
        with open(detection_path, encoding='utf-8') as handle:
            detection = json.load(handle)
        ok, reason = quality_gate(detection, args)
        if not ok:
            skipped[reason.split(' ')[0]] = skipped.get(
                reason.split(' ')[0], 0) + 1
            continue
        label, fraction, reason = build_label(
            name, split, path, detection, args, camera_matrix, distortion,
            cell_from_camera)
        if label is None:
            skipped[reason.split(' ')[0]] = skipped.get(
                reason.split(' ')[0], 0) + 1
            continue
        records.append((label, path, detection))
        images[name] = cv2.imread(path)

    test_names = [name.strip() for name in args.test_names.split(',')
                  if name.strip()]
    for name in test_names:
        path = os.path.join(args.raw_root, name, 'color.png')
        detection_path = os.path.join(args.test_detections, name + '.json')
        if (not os.path.exists(path) or not os.path.exists(detection_path)
                or os.path.getsize(detection_path) == 0):
            skipped['missing test frame'] = skipped.get(
                'missing test frame', 0) + 1
            continue
        with open(detection_path, encoding='utf-8') as handle:
            detection = json.load(handle)
        ok, reason = quality_gate(detection, args)
        if not ok:
            skipped[reason.split(' ')[0]] = skipped.get(
                reason.split(' ')[0], 0) + 1
            continue
        label, fraction, reason = build_label(
            name, 'test', path, detection, args, camera_matrix, distortion,
            cell_from_camera)
        if label is None:
            skipped[reason.split(' ')[0]] = skipped.get(
                reason.split(' ')[0], 0) + 1
            continue
        records.append((label, path, detection))
        images[name] = cv2.imread(path)

    labels_path = os.path.join(args.out, 'labels.jsonl')
    with open(labels_path, 'w', encoding='utf-8'):
        pass
    counts = {'train': 0, 'val': 0, 'test': 0}
    visible_counts = {'visible': 0, 'hidden': 0}
    for label, path, _ in records:
        counts[label.split] += 1
        visible_counts['visible'] += sum(label.visible)
        visible_counts['hidden'] += 4 - sum(label.visible)
        raw = raw_corners(
            label.center_m, label.yaw_rad, label.length_m, label.width_m,
            label.height_m, camera_matrix, distortion, cell_from_camera)
        payload = label.as_dict()
        payload['corners_raw_px'] = [[float(value) for value in corner]
                                     for corner in raw]
        with open(labels_path, 'a', encoding='utf-8') as handle:
            handle.write(json.dumps(payload, sort_keys=True) + '\n')
        if not args.no_images:
            write_image_and_label(args.out, label, path, raw, 640, 480)

    if not args.no_images:
        write_dataset_yaml(args.out)

    review_dir = os.path.join(args.out, 'review')
    os.makedirs(review_dir, exist_ok=True)
    ordered = sorted(records, key=lambda item: (
        min(item[0].quality.get('corner_tray_fraction', [1.0])),
        item[0].quality.get('edge_rms_mm', 0.0)
        + 2.0 * item[0].quality.get('reprojection_rms_px', 0.0)))
    review_path = os.path.join(review_dir, 'review.jsonl')
    with open(review_path, 'w', encoding='utf-8') as handle:
        for priority, (label, _, _) in enumerate(ordered):
            handle.write(json.dumps({
                'priority': priority,
                'name': label.name,
                'split': label.split,
                'quality': label.quality,
                'visible': list(label.visible),
            }, sort_keys=True) + '\n')
    for sheet_index in range(0, len(ordered), args.review_tiles):
        chunk = [item[0] for item in ordered[
            sheet_index:sheet_index + args.review_tiles]]
        contact_sheet(
            chunk, images,
            os.path.join(review_dir, 'worst_{:03d}.png'.format(sheet_index)),
            columns=4)

    manifest = {
        'created': '2026-12-02',
        'frames': os.path.abspath(args.frames),
        'detections': os.path.abspath(args.detections),
        'raw_root': os.path.abspath(args.raw_root),
        'test_detections': os.path.abspath(args.test_detections),
        'test_names': test_names,
        'split_index': args.split_index,
        'gates': {
            'max_edge_rms_mm': args.max_edge_rms_mm,
            'min_edge_rms_mm': args.min_edge_rms_mm,
            'max_reproj_px': args.max_reproj_px,
            'min_inliers': args.min_inliers,
            'min_white_fraction': args.min_white_fraction,
        },
        'counts': counts,
        'visibility': visible_counts,
        'skipped': skipped,
        'label_source': ('known-rectangle search/seed fit; labels are '
                         'detector measurements, not human clicks'),
        'labels_sha256': sha256(labels_path),
        'data_yaml': None if args.no_images else os.path.join(
            args.out, 'data.yaml'),
    }
    with open(os.path.join(args.out, 'manifest.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(manifest, handle, indent=2, sort_keys=True)
    print(json.dumps(manifest, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
