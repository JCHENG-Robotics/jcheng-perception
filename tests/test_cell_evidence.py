"""Cross-checks between the registered PiPER cell chain and its evidence.

``config/cell_piper_x.yaml`` is the number source consumers read. These tests
guard it against drift from the measurements it cites: the four touch points,
the fitted ``T_cell_base``, the top-camera extrinsic and the TCP stay on the
2026-11-30 measurement; the wrist camera matrix is the 2026-12-03
working-range kinematic package and is paired with
``config/wrist_kinematics_piper_x.yaml``.

The FK chain below is ``base_link -> link6`` (flange) from the PiPER X
description, with every joint sign positive; it reproduces the recorded touch
points to <= 0.3 mm. The physical gripper is not the URDF
``piper_x_with_gripper``: the TCP is the measured 150 mm tool offset on the
flange, applied after the FK.
"""

import json
import math

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.cell_fit import fit_cell_transform, load_touch_points
from jcheng_perception_core.cell_frame import (
    apply_view_bias,
    load_cell_frame,
    transform_between,
)

CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
EVIDENCE = REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
KINEMATIC_EVIDENCE = REPO_ROOT / 'evidence' / 'kinematic_20261203'
TOOL_OFFSET_M = 0.150
# 2026-12-04 working-plane corrections folded into the registry
# (evidence/calibration_20261204_working_plane/README.md): the top camera
# under-reports cell x by 27 mm, and the in-jaw tray centre sits 7 mm ahead of
# the fingertip midpoint (cell +x = flange -y at the grasp orientation).
WORKING_PLANE_X_BIAS_M = 0.027
GRASP_FORWARD_OFFSET_M = 0.007

# piper_x_description.urdf, base_link -> link6 (flange). All joint signs
# positive; verified against the four touch points to <= 0.3 mm.
CHAIN = (
    (np.array([0.0, 0.0, 0.123]), (0.0, 0.0, np.pi)),
    (np.array([0.0, 0.0, 0.0]), (-np.pi / 2, -3.005806, -np.pi)),
    (np.array([0.28503, 0.0, 0.0]), (0.0, 0.0, 2.8380798)),
    (np.array([0.27364, 0.0, 0.0]), (0.0, 0.0, 0.0806342)),
    (np.array([0.07466, 0.0, 0.0]), (-np.pi / 2, np.pi / 2, 0.0)),
    (np.array([0.0, -0.035, 0.0]), (np.pi / 2, 0.0, 0.0)),
)


def _rot(roll, pitch, yaw):
    """Return the fixed-axis roll/pitch/yaw rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _hom(matrix, translation):
    """Return a 4x4 homogeneous transform."""
    transform = np.eye(4)
    transform[:3, :3] = matrix
    transform[:3, 3] = translation
    return transform


def _rz(angle):
    """Return a rotation about z."""
    return _rot(0.0, 0.0, angle)


def fk_flange(joints_deg):
    """Return ``T_base_flange`` for bus-measured joint angles in degrees."""
    transform = np.eye(4)
    for index, (xyz, rpy) in enumerate(CHAIN):
        transform = transform @ _hom(_rot(*rpy), xyz)
        transform = transform @ _hom(_rz(math.radians(joints_deg[index])),
                                    np.zeros(3))
    return transform


def fk_tcp(joints_deg):
    """Return ``T_base_tcp`` with the measured 150 mm tool offset."""
    return fk_flange(joints_deg) @ _hom(np.eye(3), [0.0, 0.0, TOOL_OFFSET_M])


def _evidence(name):
    """Load one evidence JSON file."""
    return json.loads((EVIDENCE / name).read_text())


def _registry():
    """Load the measured registry."""
    return load_cell_frame(CONFIG)


def _edge(cell, child):
    """Return the registered edge whose child is ``child``."""
    for edge in cell.edges:
        if edge.child == child:
            return edge
    raise AssertionError('no registered edge to {}'.format(child))


def test_fk_reproduces_the_recorded_touch_points():
    """The kinematics copy still maps the recorded joints to the recorded base."""
    for entry in _evidence('touch_points.json')['points']:
        estimated = fk_tcp(entry['joints_deg'])[:3, 3]
        error_mm = np.linalg.norm(estimated - np.array(entry['base'])) * 1e3
        assert error_mm <= 0.5, (
            'point {}: FK/base mismatch {:.3f} mm'.format(
                entry['label'], error_mm))


def test_registered_cell_base_is_the_documented_design_datum():
    """The registered edge is the design translation, not the four-point fit."""
    cell = _registry()
    transform = transform_between(cell, 'cell', 'base_link')
    expected = _hom(np.eye(3), [-0.056, 0.0, 0.01058])
    assert np.abs(transform - expected).max() <= 1e-12


def test_touch_point_fit_reproduces_the_recorded_residual():
    """The four-point fit still scores what the registry claims it scored."""
    points, _ = load_touch_points(EVIDENCE / 'touch_points.json')
    fit = fit_cell_transform(points)
    recorded = _evidence('cell_fit_result.json')
    assert fit.translation_rms_mm == pytest.approx(
        recorded['translation_rms_mm'], abs=0.01)
    assert fit.translation_max_mm == pytest.approx(
        recorded['translation_max_mm'], abs=0.01)
    assert fit.rotation_rms_deg == pytest.approx(
        recorded['rotation_rms_deg'], abs=0.01)


def test_registered_design_datum_stays_within_the_known_hand_guided_error():
    """Replaying the registered design datum exposes the recorded B/D error."""
    cell = _registry()
    transform = transform_between(cell, 'cell', 'base_link')
    errors_mm = []
    for entry in _evidence('touch_points.json')['points']:
        tcp = fk_tcp(entry['joints_deg'])[:3, 3]
        estimated = transform @ np.array([*tcp, 1.0])
        errors_mm.append(
            np.linalg.norm(estimated[:3] - np.array(entry['cell'])) * 1e3)
    errors_mm = np.asarray(errors_mm)
    # B and D carry ~10 mm of hand-guided positioning error; the design datum
    # is kept because four noisy points must not redefine the cell axes.
    assert errors_mm.max() <= 11.0
    assert math.sqrt(float(np.mean(errors_mm ** 2))) <= 8.0


def test_registered_residuals_match_the_fitted_evidence():
    """The residual block fields agree with the recorded fit."""
    cell = _registry()
    fit = _evidence('cell_fit_result.json')
    residual = _edge(cell, 'base_link').residual
    assert residual is not None
    assert residual.samples == fit['samples'] == 4
    assert abs(residual.translation_rms_mm
               - fit['translation_rms_mm']) <= 0.05
    assert abs(residual.rotation_rms_deg - fit['rotation_rms_deg']) <= 0.05
    assert abs(residual.held_out_max_mm - fit['held_out_max_mm']) <= 0.05


def test_replaying_the_registry_reproduces_the_leave_one_out_worst_point():
    """The recorded leave-one-out worst point is still reproducible."""
    points, _ = load_touch_points(EVIDENCE / 'touch_points.json')
    worst_mm = 0.0
    for index in range(len(points)):
        fit = fit_cell_transform(
            [point for other, point in enumerate(points) if other != index],
            [points[index]])
        worst_mm = max(worst_mm, fit.holdout_max_mm)
    recorded = _evidence('cell_fit_result.json')['held_out_max_mm']
    assert worst_mm == pytest.approx(recorded, abs=0.01)


def test_board_centre_matches_the_recorded_grid_geometry():
    """The metadata centre is derivable from A, the axes and the grid size."""
    board = _evidence('top_extrinsic_result.json')['board']
    half_long = (board['inner_corners'][0] - 1) / 2.0 * board['square_m']
    half_short = (board['inner_corners'][1] - 1) / 2.0 * board['square_m']
    expected = (
        np.array(board['A_cell_m'])
        + half_long * np.array(board['u_long_cell'])
        + half_short * np.array(board['v_short_cell'])
    )
    assert np.allclose(board['centre_cell_m'], expected, atol=1e-9)
    summary_board = _evidence('summary.json')['board']
    assert np.allclose(summary_board['centre_cell_m'], expected, atol=1e-9)


def test_top_extrinsic_matches_the_evidence():
    """The registered top extrinsic is the measured matrix, not a stale edit.

    The 2026-12-04 working-plane correction is a separate ``view_bias`` on
    the same edge (see ``test_top_view_bias_is_registered``), so the stored
    matrix must stay byte-for-byte the PnP measurement.
    """
    cell = _registry()
    evidence = _evidence('top_extrinsic_result.json')
    measured = np.array(evidence['T_cell_cam'])
    matrix = _edge(cell, 'camera_color_optical_frame').matrix
    assert np.abs(matrix - measured).max() <= 1e-9
    rotation = matrix[:3, :3]
    assert np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-6)
    assert np.linalg.det(rotation) == pytest.approx(1.0, abs=1e-9)
    residual = _edge(cell, 'camera_color_optical_frame').residual
    assert residual is not None
    assert abs(residual.translation_rms_mm
               - evidence['plane_rms_mm']) <= 0.01
    worst_fold = max(entry['plane_max_mm']
                     for entry in evidence['cross_validation'])
    assert abs(residual.held_out_max_mm - worst_fold) <= 0.01


def test_top_camera_bias_is_not_adopted():
    """The +27 mm working-plane bias is measured but deliberately not applied.

    The 2026-12-04 multi-point check found the camera x error changes sign
    across the table, so a constant offset is not supported. The edge must
    stay the untouched measured baseline until the 9+3 study decides.
    """
    cell = _registry()
    assert _edge(cell, 'camera_color_optical_frame').view_bias is None
    record = (REPO_ROOT / 'evidence' / 'calibration_20261204_multipoint'
              / 'README.md')
    assert record.is_file()
    assert 'not supported' in record.read_text(encoding='utf-8')


def _biased_registry():
    """A synthetic registry carrying a view bias (the parser path)."""
    document = {
        'schema': 'jcheng.perception.cell_frame.v1',
        'cell': {'id': 'cell_test', 'root_frame': 'cell',
                 'base_frame': 'base_link', 'basis': 'measured'},
        'transforms': [
            {'parent': 'cell', 'child': 'base_link', 'method': 'touch_points',
             'calibration_id': 'calib_base_test', 'date': '2026-12-04',
             'evidence': 'evidence/calibration_20261204_working_plane/README.md',
             'verification': 'Unverified', 'matrix': np.eye(4).tolist()},
            {
            'parent': 'cell', 'child': 'camera_color_optical_frame',
            'method': 'pnp_tag', 'calibration_id': 'calib_test',
            'date': '2026-12-04',
            'evidence': 'evidence/calibration_20261204_working_plane/README.md',
            'verification': 'Partially verified',
            'matrix': np.eye(4).tolist(),
            'residual': {'translation_rms_mm': 0.3, 'rotation_rms_deg': 0.05,
                         'held_out_max_mm': 0.6, 'samples': 88},
            'view_bias': {
                'offset_m': [0.027, 0.0, 0.0],
                'sigma_m': [0.010, 0.010, 0.010],
                'samples': 1, 'date': '2026-12-04',
                'calibration_id': 'calib_top_x_bias_20261204',
                'evidence':
                    'evidence/calibration_20261204_working_plane/README.md',
                'verification': 'Partially verified'},
            },
        ],
    }
    from jcheng_perception_core.cell_frame import parse_cell_frame
    return parse_cell_frame(document)


def test_view_bias_shifts_an_emitted_target():
    """Both the centre and the transform translation move; yaw is untouched."""
    cell = _biased_registry()
    transform = np.eye(4)
    transform[:3, :3] = np.array([
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0]])
    transform[:3, 3] = [0.2, 0.1, 0.017]
    document = {'center_m': [0.2, 0.1], 'transform': transform.tolist(),
                'yaw_deg': 3.0}
    shifted = apply_view_bias(
        cell, 'camera_color_optical_frame', document)
    assert shifted['center_m'] == pytest.approx(
        [0.2 + WORKING_PLANE_X_BIAS_M, 0.1])
    moved = np.array(shifted['transform'])
    assert moved[:3, 3] == pytest.approx(
        [0.2 + WORKING_PLANE_X_BIAS_M, 0.1, 0.017])
    assert np.abs(moved[:3, :3] - transform[:3, :3]).max() == 0.0
    assert shifted['yaw_deg'] == 3.0
    assert shifted['view_bias_m'] == pytest.approx(
        [WORKING_PLANE_X_BIAS_M, 0.0, 0.0])
    # the input document is not mutated
    assert document['center_m'] == [0.2, 0.1]


def test_view_bias_is_a_no_op_for_an_unbiased_frame():
    document = {'center_m': [0.1, 0.2], 'transform': np.eye(4).tolist()}
    assert apply_view_bias(_registry(), 'camera_color_optical_frame',
                           document) is document


def test_tcp_and_wrist_tools_match_the_evidence():
    """The TCP keeps the measured 150 mm and adds the 7 mm grasp offset.

    The flange-to-tip offset stays 150 mm (2026-11-30 caliper). The 2026-12-04
    place measurement adds ``f = +0.007 m`` along cell +x, which is flange -y
    at the grasp orientation in ``grasp_mve.py``. Tilt is not measured, so the
    rotation stays identity, and the jaw mapping carries the measured points.
    """
    cell = _registry()
    tools = {tool.name: tool for tool in cell.tools}
    tcp = tools['tcp_left'].matrix
    expected = _hom(np.eye(3), [0.0, 0.0, TOOL_OFFSET_M])
    expected[1, 3] = -GRASP_FORWARD_OFFSET_M
    assert np.abs(tcp - expected).max() == 0.0
    assert np.abs(tcp[:3, :3] - np.eye(3)).max() == 0.0

    jaw = tools['tcp_left'].jaw
    assert jaw is not None
    assert jaw.command_to_mm == pytest.approx(1000.0)
    assert jaw.gap_mm(0.0995) == pytest.approx(99.5, abs=0.01)
    assert [command for command, _ in jaw.gap_samples_mm] == [
        0.0626, 0.075, 0.0995]
    assert jaw.tilt_deg is None

    kinematic = json.loads(
        (KINEMATIC_EVIDENCE / 'j4ext_20261203'
         / 'kinematic_result_merged.json').read_text())
    wrist_tool = tools['wrist_camera_left']
    measured = np.array(kinematic['T_flange_cam']).reshape(4, 4)
    assert np.abs(wrist_tool.matrix - measured).max() <= 1e-5
    assert wrist_tool.calibration_id == (
        'calib_flange_left_wrist_20261203_j4band')
    axis = wrist_tool.matrix[:3, :3] @ np.array([0.0, 0.0, 1.0])
    tilt_deg = math.degrees(math.acos(float(np.clip(axis[2], -1.0, 1.0))))
    assert tilt_deg >= 25.0
