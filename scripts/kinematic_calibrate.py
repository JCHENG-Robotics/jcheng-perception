#!/usr/bin/env python3
"""Joint-zero and link-length calibration from fixed-board poses.

The 2026-12-03 hand-eye attempt showed the residual is pose-dependent: a
single tool transform cannot reconcile the poses, so the arm pose model
itself is off. This tool fits the model that matters for the wrist view:

* 6 joint zero offsets,
* 5 link-length corrections (base height, upper arm, forearm, wrist offset,
  flange offset),
* the flange->camera transform,
* one fixed board pose in the base frame,

by minimising the disagreement of the board pose across all captures. The
board must not move; the joint values come from the gateway state.

It reads the same `pnp.jsonl` as `handeye_calibrate.py detect` (per pose:
`joints_deg`, `T_cam_board`) and the runtime kinematics. Leave-one-out
reports how well the fitted model predicts a pose it was not fitted on.

    python3 scripts/kinematic_calibrate.py --dir /tmp/kc --system-root ~/jcheng-system
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'wrist_intrinsics_result.json')
# (link index, xyz axis) whose length is adjustable:
# base height z, upper arm x, forearm x, wrist offset x, flange offset y.
LENGTH_LINKS = ((0, 2), (2, 0), (3, 0), (4, 0), (5, 1))


class KinematicError(RuntimeError):
    """Raised when the calibration data or model is unusable."""


def load_links(system_root, kinematics=None):
    """Return the nominal link list from the runtime kinematics."""
    import yaml

    path = kinematics or os.path.join(
        str(system_root), 'configs', 'robots', 'piper_x', 'kinematics.yaml')
    with open(path, encoding='utf-8') as handle:
        payload = yaml.safe_load(handle)
    links = []
    for link in payload['links']:
        links.append({
            'xyz': np.asarray(link['xyz'], dtype=np.float64),
            'rpy': np.asarray(link['rpy'], dtype=np.float64),
        })
    if len(links) != 6:
        raise KinematicError('expected 6 links, got {}'.format(len(links)))
    return links, payload


def _rotation(rpy):
    # System convention: Rz(yaw) @ Ry(pitch) @ Rx(roll) for (roll, pitch, yaw).
    return Rotation.from_euler('xyz', rpy, degrees=False).as_matrix()


def _transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation, dtype=np.float64)
    return matrix


def fk(joints_rad, links, zeros, deltas):
    """Forward kinematics with joint zeros and link-length corrections."""
    transform = np.eye(4)
    for index, link in enumerate(links):
        xyz = link['xyz'].copy()
        for delta_index, (link_index, axis) in enumerate(LENGTH_LINKS):
            if index == link_index:
                xyz[axis] += deltas[delta_index]
        origin = _transform(_rotation(link['rpy']), xyz)
        motion = _transform(
            _rotation([0.0, 0.0, joints_rad[index] + zeros[index]]),
            np.zeros(3))
        transform = transform @ origin @ motion
    return transform


def _initial_board(poses, links, handeye):
    """Return the mean board pose under the nominal model."""
    boards = []
    for pose in poses:
        joints = np.radians(np.asarray(pose['joints_deg'], dtype=np.float64))
        cam_board = np.asarray(pose['T_cam_board'],
                               dtype=np.float64).reshape(4, 4)
        boards.append(fk(joints, links, np.zeros(6), np.zeros(5))
                      @ handeye @ cam_board)
    rotations = [board[:3, :3] for board in boards]
    mean_rotation = Rotation.from_matrix(rotations).mean().as_matrix()
    translation = np.mean([board[:3, 3] for board in boards], axis=0)
    return _transform(mean_rotation, translation)


def _pack(zeros, deltas, handeye, boards, free_groups):
    parts = [zeros, deltas, handeye[:3, 3],
             Rotation.from_matrix(handeye[:3, :3]).as_rotvec()]
    for group in free_groups:
        board = boards[group]
        parts.append(board[:3, 3])
        parts.append(Rotation.from_matrix(board[:3, :3]).as_rotvec())
    return np.concatenate(parts)


def _unpack(vector, free_groups, fixed):
    zeros = vector[0:6]
    deltas = vector[6:11]
    handeye = _transform(Rotation.from_rotvec(vector[14:17]).as_matrix(),
                         vector[11:14])
    boards = dict(fixed)
    for index, group in enumerate(free_groups):
        base = 17 + 6 * index
        boards[group] = _transform(
            Rotation.from_rotvec(vector[base + 3:base + 6]).as_matrix(),
            vector[base:base + 3])
    return zeros, deltas, handeye, boards


def _group(pose):
    return int(pose.get('board_group', 0))


def _residual(vector, poses, links, init_vector, prior, free_groups, fixed):
    zeros, deltas, handeye, boards = _unpack(vector, free_groups, fixed)
    residuals = []
    for pose in poses:
        joints = np.radians(np.asarray(pose['joints_deg'], dtype=np.float64))
        cam_board = np.asarray(pose['T_cam_board'],
                               dtype=np.float64).reshape(4, 4)
        estimate = fk(joints, links, zeros, deltas) @ handeye @ cam_board
        delta = np.linalg.inv(boards[_group(pose)]) @ estimate
        residuals.extend(delta[:3, 3])
        residuals.extend(Rotation.from_matrix(delta[:3, :3]).as_rotvec())
    # Weak priors pin the remaining gauge (joint1 zero vs board yaw,
    # hand-eye vs board).
    residuals.extend(zeros * prior['zero'])
    residuals.extend(deltas * prior['length'])
    # Pin the hand-eye toward its prior; a free board group is otherwise
    # unconstrained, a fixed one comes from an absolute measurement.
    residuals.extend((vector[11:17] - init_vector[11:17]) * prior['handeye'])
    return np.asarray(residuals, dtype=np.float64)


def _spread(poses, links, zeros, deltas, handeye, boards):
    """Return ``(position_spread_mm, rotation_spread_deg)`` per board group."""
    worst_position = 0.0
    worst_rotation = 0.0
    for group in sorted({_group(pose) for pose in poses}):
        group_poses = [pose for pose in poses if _group(pose) == group]
        board = boards[group]
        for pose in group_poses:
            joints = np.radians(np.asarray(pose['joints_deg'],
                                          dtype=np.float64))
            cam_board = np.asarray(pose['T_cam_board'],
                                   dtype=np.float64).reshape(4, 4)
            estimate = fk(joints, links, zeros, deltas) @ handeye @ cam_board
            delta = np.linalg.inv(board) @ estimate
            worst_position = max(worst_position,
                                 float(np.linalg.norm(delta[:3, 3])) * 1e3)
            worst_rotation = max(worst_rotation, math.degrees(
                np.linalg.norm(Rotation.from_matrix(
                    delta[:3, :3]).as_rotvec())))
    return worst_position, worst_rotation


def fit(poses, links, handeye_init, prior=None, board_fixed=None,
        boards_fixed=None):
    """Fit the kinematic parameters; returns a result dict and the vector.

    The board pose is free per ``board_group``. Fixing one group from an
    absolute measurement (``boards_fixed``, or ``board_fixed`` for group 0)
    removes the translation gauge: without it a constant offset of the whole
    chain is absorbed into the board and the fit cannot see it.
    """
    if len(poses) < 5:
        raise KinematicError('at least 5 poses are required')
    groups = sorted({_group(pose) for pose in poses})
    fixed = {}
    if boards_fixed:
        fixed.update({int(key): np.asarray(value, dtype=np.float64).reshape(4, 4)
                      for key, value in boards_fixed.items()})
    if board_fixed is not None:
        fixed[groups[0]] = board_fixed
    free_groups = [group for group in groups if group not in fixed]
    boards_init = {}
    for group in groups:
        if group in fixed:
            boards_init[group] = fixed[group]
        else:
            boards_init[group] = _initial_board(
                [pose for pose in poses if _group(pose) == group],
                links, handeye_init)
    # Weak priors only pin the gauge (joint1 zero vs board yaw); stronger
    # weights dominate the data and bias the fit.
    prior = prior or {'zero': 0.02, 'length': 0.02, 'handeye': 0.02}
    init_vector = _pack(np.zeros(6), np.zeros(5), handeye_init, boards_init,
                        free_groups)
    lower = np.concatenate([
        np.full(6, -0.15), np.full(5, -0.04),
        np.full(3, -0.15), np.full(3, -0.80),
    ] + [np.concatenate([np.full(3, -0.60), np.full(3, -math.pi)])
         for _ in free_groups])
    upper = np.concatenate([
        np.full(6, 0.15), np.full(5, 0.04),
        np.full(3, 0.15), np.full(3, 0.80),
    ] + [np.concatenate([np.full(3, 0.60), np.full(3, math.pi)])
         for _ in free_groups])
    solution = least_squares(
        _residual, init_vector, bounds=(lower, upper),
        args=(poses, links, init_vector, prior, free_groups, fixed),
        loss='soft_l1', f_scale=0.01, max_nfev=4000, x_scale='jac',
        verbose=0)
    zeros, deltas, handeye, boards = _unpack(solution.x, free_groups, fixed)
    before = _spread(poses, links, np.zeros(6), np.zeros(5), handeye_init,
                     boards_init)
    after = _spread(poses, links, zeros, deltas, handeye, boards)
    result = {
        'poses': len(poses),
        'board_fixed': bool(fixed),
        'board_groups': groups,
        'fixed_groups': sorted(fixed),
        'cost': float(solution.cost),
        'optimality': float(solution.optimality),
        'before': {'position_mm': before[0], 'rotation_deg': before[1]},
        'after': {'position_mm': after[0], 'rotation_deg': after[1]},
        'zeros_deg': [float(value) for value in np.degrees(zeros)],
        'length_delta_mm': [
            float(value * 1e3) for value in deltas],
        'T_flange_cam': [float(value) for value in handeye.reshape(-1)],
        'T_base_board': [float(value) for value in
                         boards[groups[0]].reshape(-1)],
        'boards': {str(group): [float(value) for value in
                                boards[group].reshape(-1)]
                   for group in groups},
    }
    return result, solution.x


def leave_one_out(poses, links, handeye_init, prior=None, board_fixed=None,
                  boards_fixed=None):
    """Fit on N-1 poses and score the held-out pose against its board."""
    errors = []
    for index in range(len(poses)):
        train = [pose for i, pose in enumerate(poses) if i != index]
        if len(train) < 5:  # fit() needs five poses
            continue
        held = poses[index]
        if _group(held) not in {_group(pose) for pose in train}:
            continue  # the only pose in its board group
        result, _ = fit(train, links, handeye_init, prior, board_fixed,
                        boards_fixed)
        zeros = np.radians(np.asarray(result['zeros_deg'], dtype=np.float64))
        deltas = np.asarray(result['length_delta_mm'], dtype=np.float64) / 1e3
        handeye = np.asarray(result['T_flange_cam'],
                             dtype=np.float64).reshape(4, 4)
        board = np.asarray(result['boards'][str(_group(held))],
                           dtype=np.float64).reshape(4, 4)
        pose = poses[index]
        joints = np.radians(np.asarray(pose['joints_deg'], dtype=np.float64))
        cam_board = np.asarray(pose['T_cam_board'],
                               dtype=np.float64).reshape(4, 4)
        estimate = fk(joints, links, zeros, deltas) @ handeye @ cam_board
        delta = np.linalg.inv(board) @ estimate
        errors.append({
            'held_out': index,
            'position_mm': float(np.linalg.norm(delta[:3, 3]) * 1e3),
            'rotation_deg': float(math.degrees(np.linalg.norm(
                Rotation.from_matrix(delta[:3, :3]).as_rotvec()))),
        })
    return errors


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dir', required=True)
    parser.add_argument('--system-root', default=os.path.expanduser(
        '~/01_Projects/jcheng-robotics/jcheng-system'))
    parser.add_argument('--kinematics', default=None)
    parser.add_argument('--handeye', default=os.path.join(
        ROOT, 'evidence', 'calibration_20261130_cell_frame',
        'handeye_result.json'))
    parser.add_argument('--pnp', default='pnp.jsonl')
    parser.add_argument('--result', default='kinematic_result.json')
    parser.add_argument('--board-base', default=None,
                        help='fix the board pose in the base frame from an '
                             'absolute measurement: "x,y,z,yaw_deg" (metres, '
                             'degrees). Removing this gauge freedom is what '
                             'lets a constant chain offset be fitted. Only '
                             'valid when the measured board frame is a pure '
                             'yaw; use --board-base-file otherwise.')
    parser.add_argument('--board-base-group', type=int, default=0,
                        help='board group index that --board-base/-file fixes '
                             '(rows carry "board_group", default 0)')
    parser.add_argument('--board-base-file', default=None,
                        help='JSON with the measured board pose in the base '
                             'frame: {"T_base_board": [16 floats], ...}. The '
                             'full rotation matters because the board frame '
                             'from a PnP solve is not a pure yaw.')
    parser.add_argument('--no-holdout', action='store_true')
    args = parser.parse_args(argv)
    links, _ = load_links(args.system_root, args.kinematics)
    with open(args.handeye, encoding='utf-8') as handle:
        handeye = np.asarray(json.load(handle)['T_flange_cam'],
                             dtype=np.float64).reshape(4, 4)
    poses = []
    with open(os.path.join(args.dir, args.pnp), encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if line:
                poses.append(json.loads(line))
    if len(poses) < 5:
        raise SystemExit('need at least 5 poses, got {}'.format(len(poses)))
    board_fixed = None
    boards_fixed = {}
    if args.board_base_file:
        with open(args.board_base_file, encoding='utf-8') as handle:
            payload = json.load(handle)
        boards_fixed[args.board_base_group] = np.asarray(
            payload['T_base_board'], dtype=np.float64).reshape(4, 4)
    elif args.board_base:
        values = [float(value) for value in args.board_base.split(',')]
        if len(values) != 4:
            raise SystemExit('--board-base needs "x,y,z,yaw_deg"')
        boards_fixed[args.board_base_group] = _transform(
            Rotation.from_euler('z', math.radians(values[3])).as_matrix(),
            values[:3])
    result, _ = fit(poses, links, handeye, boards_fixed=boards_fixed or None)
    if not args.no_holdout:
        result['holdout'] = leave_one_out(
            poses, links, handeye, boards_fixed=boards_fixed or None)
        result['holdout_max_mm'] = max(
            item['position_mm'] for item in result['holdout'])
        result['holdout_max_deg'] = max(
            item['rotation_deg'] for item in result['holdout'])
    with open(os.path.join(args.dir, args.result), 'w',
              encoding='utf-8') as handle:
        json.dump(result, handle, indent=2, sort_keys=True)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
