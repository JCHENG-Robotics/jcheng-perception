"""Slot-target tests: line fit, geometry, the recorded seated frame, gates.

The real frame is the 2026-12-01 seated-tray capture committed with the
evidence. No camera, robot or DDS is used.
"""

import json
import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import load_cell_frame, transform_between

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import slot_target  # noqa: E402

EVIDENCE = REPO_ROOT / 'evidence' / 'slot_target_20261201'
IMAGE = EVIDENCE / 'color.png'
TARGET = EVIDENCE / 'slot_target.json'
CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
INTRINSICS = (
    REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
    / 'top_intrinsics_result.json')


def _intrinsics():
    payload = json.loads(INTRINSICS.read_text(encoding='utf-8'))
    return (np.asarray(payload['K'], dtype=np.float64),
            np.asarray(payload['D'], dtype=np.float64).reshape(1, -1))


def _cell_from_camera():
    return transform_between(
        load_cell_frame(CONFIG), 'cell', 'camera_color_optical_frame')


def test_fit_line_recovers_a_noisy_line():
    rng = np.random.default_rng(3)
    direction = np.array([math.cos(0.2), math.sin(0.2)])
    normal = np.array([-direction[1], direction[0]])
    along = rng.uniform(-0.08, 0.08, 120)
    noise = rng.normal(0.0, 0.0004, len(along))
    points = (np.array([0.20, 0.03])
              + np.outer(along, direction)
              + np.outer(noise, normal))
    point, fitted, rms, maximum, inliers = slot_target.fit_line(
        points, direction)
    assert inliers >= int(0.95 * len(points))
    assert rms < 0.001
    assert maximum < 0.003
    assert abs(float(np.dot(fitted, direction))) > 0.999
    assert abs(float(np.dot(point - np.array([0.20, 0.03]), normal))) < 0.001


def test_slot_from_edges_recovers_the_constructed_slot():
    center = np.array([0.20, 0.0])
    yaw = math.radians(5.0)
    length, width = 0.128, 0.086
    long_dir = np.array([math.cos(yaw), math.sin(yaw)])
    short_dir = np.array([-long_dir[1], long_dir[0]])
    # The code assumes the near short side is the +x (camera-side) wall, so
    # the slot centre is half the length towards -x from the near line.
    near = center + long_dir * (length / 2.0)
    far = center - long_dir * (length / 2.0)
    long_sides = [
        {'point': center + short_dir * (width / 2.0),
         'direction': long_dir},
        {'point': center - short_dir * (width / 2.0),
         'direction': -long_dir},
    ]
    short_sides = [{'point': far, 'direction': short_dir}]
    geometry = slot_target.slot_from_edges(
        near, long_sides, short_sides, length=length, width=width)
    assert np.allclose(geometry['center'], center, atol=1e-12)
    assert abs(geometry['yaw_rad'] - yaw) < 1e-12
    assert abs(geometry['length_measured_m'] - length) < 1e-12
    assert abs(geometry['width_measured_m'] - width) < 1e-12


def test_slot_from_edges_uses_the_silhouette_midline():
    """A long side that slips inwards must not drag the centre with it.

    The tray is a snug fit in a 128 x 86 mm pocket, so the two long walls are
    exactly 86 mm apart.  Here the +y side is fitted 11 mm inside the true
    wall (the 2026-12-01 free fit measured 75.2 mm): the free midpoint moves by
    half of that, the silhouette midline does not.
    """
    length, width = 0.128, 0.086
    centre = np.array([0.20, 0.0])
    long_dir = np.array([1.0, 0.0])
    short_dir = np.array([0.0, 1.0])
    near = centre + long_dir * (length / 2.0)
    far = centre - long_dir * (length / 2.0)
    long_sides = [
        {'point': centre + short_dir * (width / 2.0) - short_dir * 0.011,
         'direction': long_dir},
        {'point': centre - short_dir * (width / 2.0), 'direction': -long_dir},
    ]
    short_sides = [{'point': far, 'direction': short_dir}]

    free = slot_target.slot_from_edges(
        near, long_sides, short_sides, length=length, width=width)
    assert abs(free['width_measured_m'] - (width - 0.011)) < 1e-12
    assert abs(free['width_used_m'] - (width - 0.011)) < 1e-12
    # half of the 11 mm slip becomes a centre error, towards the slipped side
    assert abs(free['center'][1] - centre[1] + 0.0055) < 1e-12

    pinned = slot_target.slot_from_edges(
        near, long_sides, short_sides, length=length, width=width,
        width_midline=centre)
    assert abs(pinned['center'][1] - centre[1]) < 1e-12
    assert abs(pinned['width_used_m'] - width) < 1e-12
    assert abs(pinned['width_pair_bias_m'] - 0.0055) < 1e-12
    assert abs(pinned['width_measured_m'] - (width - 0.011)) < 1e-12


def test_measure_slot_reproduces_the_recorded_target():
    import cv2

    image = cv2.imread(str(IMAGE))
    assert image is not None
    camera_matrix, distortion = _intrinsics()
    payload = slot_target.measure_slot(
        image, camera_matrix=camera_matrix, distortion=distortion,
        cell_from_camera=_cell_from_camera())
    recorded = json.loads(TARGET.read_text(encoding='utf-8'))
    assert np.allclose(payload['center_m'], recorded['center_m'], atol=1e-4)
    assert abs(payload['yaw_deg'] - recorded['yaw_deg']) < 1e-3
    assert np.allclose(payload['transform'], recorded['transform'], atol=1e-9)
    assert abs(payload['measured_length_mm']
               - recorded['measured_length_mm']) < 1e-6
    assert abs(payload['measured_width_mm']
               - recorded['measured_width_mm']) < 1e-6
    assert abs(payload['width_used_mm'] - 86.0) < 1e-9
    assert abs(payload['long_pair_bias_mm']
               - recorded['long_pair_bias_mm']) < 1e-6
    # the 2026-12-01 free long-side pair is 10.8 mm narrow and ~2 mm off the
    # tray midline; the bias field records that, it is not silently dropped
    assert -6.0 < payload['long_pair_bias_mm'] < -0.5


def test_measure_slot_rejects_a_wrong_pocket_length():
    import cv2

    image = cv2.imread(str(IMAGE))
    camera_matrix, distortion = _intrinsics()
    with pytest.raises(slot_target.SlotMeasurementError):
        slot_target.measure_slot(
            image, camera_matrix=camera_matrix, distortion=distortion,
            cell_from_camera=_cell_from_camera(), length=0.200)


def test_payload_is_a_top_face_pose():
    recorded = json.loads(TARGET.read_text(encoding='utf-8'))
    transform = np.asarray(recorded['transform'], dtype=np.float64)
    assert transform.shape == (4, 4)
    assert abs(transform[2, 2] - 1.0) < 1e-12
    assert np.allclose(transform[:3, 3], recorded['center_m'], atol=1e-12)
    assert abs(recorded['height_m'] - recorded['center_m'][2]) < 1e-12
