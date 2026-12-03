#!/usr/bin/env python3
"""Wrist hand-eye recalibration from static poses (TSAI, offline).

The 2026-11-30 calibration used the recording adapter's trajectory and frames.
This tool takes the simpler static-pose capture used by the P3 work: for each
pose one wrist frame plus the measured joints (radians or degrees), then:

* ``detect`` solves the 11x8 / 17 mm board PnP with the wrist intrinsics and
  writes one row per pose with ``T_base_flange`` (runtime kinematics) and
  ``T_cam_board``;
* ``calibrate`` runs ``cv2.calibrateHandEye`` (TSAI) and reports the fixed-board
  base spread and the camera-axis tilt, which are the quality gates.

No camera and no arm are touched here; the images and joints come from a
supervised capture.

    python3 scripts/handeye_calibrate.py detect --dir /tmp/he \
      --system-root ~/jcheng-system
    python3 scripts/handeye_calibrate.py calibrate --dir /tmp/he
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'wrist_intrinsics_result.json')
PATTERN = (11, 8)
SQUARE_M = 0.017


class HandEyeError(RuntimeError):
    """Raised when a pose cannot be detected or the solve is underdetermined."""


def load_poses(path):
    """Return the poses.jsonl rows."""
    rows = []
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    if not rows:
        raise HandEyeError('poses.jsonl is empty')
    return rows


def load_intrinsics(path):
    """Return ``(camera_matrix, distortion)`` for the wrist camera."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1))


def load_chain(system_root, kinematics=None):
    """Load the runtime arm chain so the FK matches the servo client."""
    system_core = os.path.join(str(system_root), 'ros2_ws', 'src',
                               'jcheng_system_core')
    if not os.path.isdir(system_core):
        raise HandEyeError('system core not found at {}'.format(system_core))
    if system_core not in sys.path:
        sys.path.insert(0, system_core)
    from jcheng_system_core.kinematics import ArmChain  # noqa: E402

    path = kinematics or os.path.join(
        str(system_root), 'configs', 'robots', 'piper_x', 'kinematics.yaml')
    return ArmChain.from_file(path)


def detect_board(image_path, camera_matrix, distortion):
    """Return ``(T_cam_board, reprojection_px)`` for one wrist frame."""
    import cv2

    image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise HandEyeError('cannot read {}'.format(image_path))
    ok, corners = cv2.findChessboardCornersSB(
        image, PATTERN, flags=cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_ACCURACY)
    if not ok:
        raise HandEyeError('no chessboard in {}'.format(image_path))
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 1e-3)
    corners = cv2.cornerSubPix(image, corners, (5, 5), (-1, -1), criteria)
    object_points = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    object_points[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(
        -1, 2) * SQUARE_M
    ok, rvec, tvec = cv2.solvePnP(
        object_points, corners, camera_matrix, distortion,
        flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise HandEyeError('PnP failed for {}'.format(image_path))
    projected = cv2.projectPoints(
        object_points, rvec, tvec, camera_matrix, distortion)[0].reshape(-1, 2)
    error = float(np.linalg.norm(
        projected - corners.reshape(-1, 2), axis=1).mean())
    rotation, _ = cv2.Rodrigues(rvec)
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = tvec.ravel()
    return transform, error


def _hom(rotation, translation):
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = np.asarray(translation).reshape(3)
    return transform


def _rotation_deg(first, second):
    delta = first.T @ second
    cosine = (np.trace(delta) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def calibrate_from_poses(poses, chain):
    """Run TSAI over ``[{'joints_deg', 'T_base_flange', 'T_cam_board'}]``."""
    import cv2

    if len(poses) < 3:
        raise HandEyeError('at least 3 poses are required')
    rotations_flange, translations_flange = [], []
    rotations_board, translations_board = [], []
    rows = []
    for pose in poses:
        if 'T_base_flange' in pose:
            base_flange = np.asarray(pose['T_base_flange'],
                                     dtype=np.float64).reshape(4, 4)
        else:
            from jcheng_system_core import kinematics as kin

            joints_deg = np.asarray(pose['joints_deg'], dtype=np.float64)
            base_flange = kin.forward(chain, np.radians(joints_deg))
        cam_board = np.asarray(pose['T_cam_board'],
                               dtype=np.float64).reshape(4, 4)
        rotations_flange.append(base_flange[:3, :3])
        translations_flange.append(base_flange[:3, 3].reshape(3, 1))
        rotations_board.append(cam_board[:3, :3])
        translations_board.append(cam_board[:3, 3].reshape(3, 1))
        rows.append({'T_base_flange': base_flange, 'T_cam_board': cam_board})
    rotation, translation = cv2.calibrateHandEye(
        rotations_flange, translations_flange, rotations_board,
        translations_board, method=cv2.CALIB_HAND_EYE_TSAI)
    flange_cam = _hom(rotation, translation.ravel())
    base_board = np.array([
        row['T_base_flange'] @ flange_cam @ row['T_cam_board']
        for row in rows])
    positions = base_board[:, :3, 3]
    centre = positions.mean(axis=0)
    spread = float(np.max(np.linalg.norm(positions - centre, axis=1)))
    rotations = base_board[:, :3, :3]
    angles = []
    for first in range(len(rotations)):
        for second in range(first + 1, len(rotations)):
            angles.append(_rotation_deg(rotations[first], rotations[second]))
    axis = rotation[:, 2]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(axis[2])))))
    return {
        'method': 'TSAI',
        'frames_used': len(rows),
        'T_flange_cam': [float(value) for value in flange_cam.reshape(-1)],
        'camera_pos_m': [float(value) for value in translation.ravel()],
        'camera_axis_in_flange': [float(value) for value in axis],
        'axis_tilt_from_flange_z_deg': round(tilt, 2),
        'board_base_center_m': [float(value) for value in centre],
        'board_base_max_spread_mm': round(spread * 1e3, 2),
        'board_base_max_rot_spread_deg': round(max(angles), 2),
        'per_pose_base_board_pos': [
            [round(float(value), 5) for value in position]
            for position in positions],
    }


def detect_dir(directory, chain, camera_matrix, distortion, output):
    """Detect the board for every pose in ``directory/poses.jsonl``."""
    from jcheng_system_core import kinematics as kin

    poses = load_poses(os.path.join(directory, 'poses.jsonl'))
    rows = []
    for pose in poses:
        image_path = pose['path']
        if not os.path.isabs(image_path):
            image_path = os.path.join(directory, image_path)
        transform, error = detect_board(
            image_path, camera_matrix, distortion)
        joints_deg = [float(value) for value in pose['joints_deg']]
        base_flange = kin.forward(chain, np.radians(joints_deg))
        rows.append({
            'index': pose.get('index', len(rows)),
            'joints_deg': joints_deg,
            'T_base_flange': [float(value)
                              for value in base_flange.reshape(-1)],
            'T_cam_board': [float(value) for value in transform.reshape(-1)],
            'reproj_px': round(error, 4),
        })
    with open(os.path.join(directory, output), 'w', encoding='utf-8') as handle:
        for row in rows:
            handle.write(json.dumps(row, sort_keys=True) + '\n')
    return rows


def calibrate_dir(directory, chain, output, max_reproj_px=1.0):
    """Calibrate from ``directory/pnp.jsonl``."""
    path = os.path.join(directory, 'pnp.jsonl')
    rows = load_poses(path)
    kept = [row for row in rows if row.get('reproj_px', 99.0) <= max_reproj_px]
    if len(kept) < 3:
        raise HandEyeError(
            'only {} poses with reproj <= {:.1f} px; need 3'.format(
                len(kept), max_reproj_px))
    result = calibrate_from_poses(kept, chain)
    result['max_reproj_px'] = max_reproj_px
    result['detections'] = len(rows)
    result['rejected_reproj'] = len(rows) - len(kept)
    result['poses'] = [{
        'index': row.get('index'),
        'reproj_px': row.get('reproj_px'),
    } for row in kept]
    with open(os.path.join(directory, output), 'w', encoding='utf-8') as handle:
        json.dump(result, handle, indent=2, sort_keys=True)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('detect', 'calibrate'))
    parser.add_argument('--dir', required=True)
    parser.add_argument('--system-root', default=os.path.expanduser(
        '~/01_Projects/jcheng-robotics/jcheng-system'))
    parser.add_argument('--kinematics', default=None)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--output', default='pnp.jsonl')
    parser.add_argument('--result', default='handeye_result.json')
    args = parser.parse_args(argv)
    try:
        chain = load_chain(args.system_root, args.kinematics)
        if args.mode == 'detect':
            camera_matrix, distortion = load_intrinsics(args.intrinsics)
            rows = detect_dir(args.dir, chain, camera_matrix, distortion,
                              args.output)
            print(json.dumps({'detected': len(rows)}, indent=2))
        else:
            result = calibrate_dir(args.dir, chain, args.result)
            print(json.dumps(result, indent=2))
    except HandEyeError as error:
        raise SystemExit(str(error))


if __name__ == '__main__':
    main()
