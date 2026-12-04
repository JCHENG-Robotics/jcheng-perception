"""Depth target core tests: geometry, synthetic scenes and the offline CLI.

The synthetic scene renders a table plane plus one box with the registered
cell transform and the top-camera intrinsics, so the projection is the one the
cell uses. No device and no arm command is involved.
"""

import json
import math
import subprocess
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import load_cell_frame, transform_between
from jcheng_perception_core.depth_target import (
    DepthCamera,
    DepthTargetError,
    detect_depth_target,
    estimate_depth_scale,
    oriented_rectangle,
)

CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
CALIBRATION = REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
INTRINSICS = json.loads(
    (CALIBRATION / 'top_intrinsics_result.json').read_text())
K = np.array(INTRINSICS['K'], dtype=np.float64)
D = np.array(INTRINSICS['D'], dtype=np.float64)

CAMERA = DepthCamera.from_mapping(
    {
        'fx': K[0, 0], 'fy': K[1, 1], 'cx': K[0, 2], 'cy': K[1, 2],
        'width': 640, 'height': 480,
    },
    {
        'k1': D[0], 'k2': D[1], 'p1': D[2], 'p2': D[3], 'k3': D[4],
    })
CELL_FROM_CAMERA = transform_between(
    load_cell_frame(CONFIG), 'cell', 'camera_color_optical_frame')
SCALE = 0.90
ROI = (0.05, 0.55, -0.25, 0.30)


def _slab(origin, direction, low, high):
    t_near = np.full(direction.shape[:2], -np.inf)
    t_far = np.full(direction.shape[:2], np.inf)
    for axis in range(3):
        with np.errstate(divide='ignore', invalid='ignore'):
            first = (low[axis] - origin[axis]) / direction[..., axis]
            second = (high[axis] - origin[axis]) / direction[..., axis]
        t_near = np.maximum(t_near, np.minimum(first, second))
        t_far = np.minimum(t_far, np.maximum(first, second))
    hit = (t_far >= t_near) & (t_far > 0)
    guess = np.where(t_near > 0, t_near, t_far)
    return np.where(hit, guess, np.inf)


def render(center_xy, yaw_deg, length, width, height, *, open_top=False,
           wall=0.002, noise_mm=0.0, seed=0, scale=SCALE):
    """Render a z-depth image (uint16 raw units) of table + one box."""
    camera_center = CELL_FROM_CAMERA[:3, 3]
    rotation = CELL_FROM_CAMERA[:3, :3]
    rays = CAMERA.rays()
    directions = (rays[..., 0:1] * rotation[:, 0]
                  + rays[..., 1:2] * rotation[:, 1] + rotation[:, 2])
    with np.errstate(divide='ignore', invalid='ignore'):
        table = -camera_center[2] / directions[..., 2]
    depth = np.where((directions[..., 2] < 0.0) & (table > 0.0),
                     table, np.inf)
    yaw = math.radians(yaw_deg)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    rotation_z = np.array(
        [[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]])
    origin = rotation_z.T @ (
        camera_center - np.array([*center_xy, 0.0]))
    local = directions @ rotation_z
    if length and width and height:
        if open_top:
            half_x = length / 2.0
            half_y = width / 2.0
            walls = [
                ((-half_x, -half_y, 0.0), (-half_x + wall, half_y, height)),
                ((half_x - wall, -half_y, 0.0), (half_x, half_y, height)),
                ((-half_x, -half_y, 0.0), (half_x, -half_y + wall, height)),
                ((-half_x, half_y - wall, 0.0), (half_x, half_y, height)),
            ]
            box = np.minimum.reduce([
                _slab(origin, local, np.array(low), np.array(high))
                for low, high in walls])
        else:
            box = _slab(
                origin, local,
                np.array([-length / 2.0, -width / 2.0, 0.0]),
                np.array([length / 2.0, width / 2.0, height]))
        depth = np.minimum(depth, box)
    if noise_mm:
        rng = np.random.default_rng(seed)
        depth = depth + rng.normal(0.0, noise_mm / 1e3, depth.shape)
    valid = np.isfinite(depth) & (depth > 0.10) & (depth < 3.0)
    raw = np.where(valid, depth / scale * 1e3, 0.0)
    return raw.astype(np.uint16)


def measure(raw, **kwargs):
    options = {'roi': ROI, 'scale': SCALE}
    options.update(kwargs)
    return detect_depth_target(
        raw.astype(np.float64) / 1e3, CAMERA, CELL_FROM_CAMERA, **options)


def test_opaque_box_pose():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    result = measure(raw)
    assert np.linalg.norm(result.center_m[:2] - (0.25, 0.10)) < 0.002
    assert abs(((result.yaw_deg - 10.0 + 90.0) % 180.0) - 90.0) < 0.3
    assert abs(result.length_m - 0.128) < 0.003
    assert abs(result.width_m - 0.086) < 0.003
    assert abs(result.height_m - 0.017) < 0.002
    assert result.fill > 0.8
    assert result.table is not None
    assert abs(result.table.offset_m) < 0.002
    assert result.table.tilt_deg < 0.2


def test_open_rim_tray_outline():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017, open_top=True)
    result = measure(raw)
    assert np.linalg.norm(result.center_m[:2] - (0.25, 0.10)) < 0.003
    assert abs(result.length_m - 0.128) < 0.006
    assert abs(result.width_m - 0.086) < 0.006
    assert abs(result.height_m - 0.017) < 0.002
    assert result.fill < 0.4
    assert result.boundary_rms_m < 0.004


def test_noise_keeps_the_pose():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017,
                 noise_mm=1.5, seed=7)
    result = measure(raw)
    assert np.linalg.norm(result.center_m[:2] - (0.25, 0.10)) < 0.005
    assert abs(result.length_m - 0.128) < 0.006
    assert abs(result.width_m - 0.086) < 0.006


def test_plane_only_is_rejected():
    raw = render((0.0, 0.0), 0.0, 0.0, 0.0, 0.0)
    with pytest.raises(DepthTargetError):
        measure(raw)


def test_roi_without_the_target_is_rejected():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    with pytest.raises(DepthTargetError):
        measure(raw, roi=(0.40, 0.55, -0.20, 0.20))


def test_depth_scale_from_the_table():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017, scale=0.80)
    scale, fit = estimate_depth_scale(
        raw.astype(np.float64) / 1e3, CAMERA, CELL_FROM_CAMERA)
    assert abs(scale - 0.80) < 0.01
    assert abs(fit.rms_m) < 0.005


def test_scale_applied_to_the_detection():
    true_scale = 0.80
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017,
                 scale=true_scale)
    result = measure(raw, scale=true_scale)
    assert np.linalg.norm(result.center_m[:2] - (0.25, 0.10)) < 0.002
    assert abs(result.length_m - 0.128) < 0.003


def test_rectangle_yaw_is_normalised():
    angle = math.radians(92.0)
    direction = np.array([math.cos(angle), math.sin(angle)])
    normal = np.array([-direction[1], direction[0]])
    points = []
    for along, across in ((-0.06, -0.04), (0.06, -0.04),
                          (0.06, 0.04), (-0.06, 0.04)):
        points.append(direction * along + normal * across)
    rectangle = oriented_rectangle(np.array(points))
    assert rectangle.length == pytest.approx(0.12)
    assert rectangle.width == pytest.approx(0.08)
    assert -90.0 <= math.degrees(rectangle.yaw_rad) < 90.0


def _meta_payload():
    return {
        'rgb_intrinsic': {
            'fx': CAMERA.fx, 'fy': CAMERA.fy, 'cx': CAMERA.cx,
            'cy': CAMERA.cy, 'width': CAMERA.width, 'height': CAMERA.height,
        },
        'rgb_distortion': {
            'k1': CAMERA.k1, 'k2': CAMERA.k2, 'p1': CAMERA.p1,
            'p2': CAMERA.p2, 'k3': CAMERA.k3,
        },
        'depth_scale': SCALE,
        'serial': 'TEST-335L',
        'sdk': 'test',
        'align_mode': 'D2C_SW',
    }


def test_cli_offline_payload(tmp_path):
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    depth_path = tmp_path / 'depth.npy'
    meta_path = tmp_path / 'meta.json'
    np.save(depth_path, raw)
    meta_path.write_text(json.dumps(_meta_payload()), encoding='utf-8')
    completed = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / 'scripts' / 'depth_target.py'),
            '--depth', str(depth_path),
            '--meta', str(meta_path),
            '--check-table',
            '--json',
        ],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    # The synthetic render is exact cell geometry; the CLI adds the registered
    # top-camera working-plane bias (calib_top_x_bias_20261204).
    assert abs(payload['center_m'][0] - (0.25 + 0.027)) < 0.003
    assert abs(payload['center_m'][1] - 0.10) < 0.003
    assert payload['view_bias_m'] == pytest.approx([0.027, 0.0, 0.0])
    assert abs(payload['dimensions_m'][0] - 0.128) < 0.003
    assert payload['depth_scale'] == pytest.approx(SCALE)
    assert payload['table_check']['scale'] == pytest.approx(SCALE, abs=0.01)
    assert len(payload['transform']) == 4
    assert 'stamp' in payload


def test_cli_no_view_bias_flag_emits_the_raw_pose(tmp_path):
    """--no-view-bias is the calibration/reproduction path: no shift, no key."""
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    depth_path = tmp_path / 'depth.npy'
    meta_path = tmp_path / 'meta.json'
    np.save(depth_path, raw)
    meta_path.write_text(json.dumps(_meta_payload()), encoding='utf-8')
    completed = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / 'scripts' / 'depth_target.py'),
            '--depth', str(depth_path),
            '--meta', str(meta_path),
            '--no-view-bias',
            '--json',
        ],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    assert abs(payload['center_m'][0] - 0.25) < 0.003
    assert 'view_bias_m' not in payload


def test_side_wall_refines_the_yaw():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017)
    result = measure(raw)
    assert result.yaw_source == 'side_wall'
    assert abs(((result.yaw_deg - 10.0 + 90.0) % 180.0) - 90.0) < 0.3
    assert result.wall_span_m > 0.05
    assert result.wall_rms_m < 0.004
    assert result.top_plane is not None
    assert result.top_plane.tilt_deg < 0.5


def test_noisy_side_wall_is_repeatable():
    yaws = []
    for seed in range(10):
        raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017,
                     noise_mm=1.5, seed=seed)
        result = measure(raw)
        assert result.yaw_source == 'side_wall'
        yaws.append(result.yaw_deg)
    assert np.std(yaws, ddof=1) < 0.5


def test_open_rim_uses_the_top_edge():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.017,
                 open_top=True, noise_mm=1.5, seed=3)
    result = measure(raw)
    assert result.yaw_source == 'top_edge'
    assert result.edge_sides >= 2
    assert abs(((result.yaw_deg - 10.0 + 90.0) % 180.0) - 90.0) < 0.5


def test_flat_object_keeps_the_seed_rectangle():
    raw = render((0.25, 0.10), 10.0, 0.128, 0.086, 0.009)
    result = measure(raw)
    assert result.yaw_source == 'seed'
    assert abs(((result.yaw_deg - 10.0 + 90.0) % 180.0) - 90.0) < 0.3
