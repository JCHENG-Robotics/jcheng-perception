"""Known-rectangle detector tests: geometry, live-image regression, CLI.

The synthetic case renders the rectangle with the measured top-camera
intrinsics and the registered cell transform, so the projection is the one the
cell uses. The real case uses the 2026-12-01 top-camera frame committed with
the box-pose evidence. No device and no arm command is used.
"""

import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.cell_frame import load_cell_frame, transform_between
from jcheng_perception_core.known_rectangle import (
    RectangleError,
    backproject_pixels,
    detect_known_rectangle,
    project_plane_points,
    projection_homography,
    rectangle_corners,
    rectangle_rotation,
)

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import box_target  # noqa: E402

EVIDENCE = REPO_ROOT / 'evidence' / 'box_pose_20261201'
CALIBRATION = REPO_ROOT / 'evidence' / 'calibration_20261130_cell_frame'
CONFIG = REPO_ROOT / 'config' / 'cell_piper_x.yaml'
IMAGE = EVIDENCE / 'top_box_1201.png'
LIVE_IMAGE = (
    REPO_ROOT / 'evidence' / 'box_detector_20261201_live' / 'top_live_1201.png')
MOVED_LIVE_IMAGE = (
    REPO_ROOT / 'evidence' / 'box_detector_20261201_live'
    / 'top_live_moved_1201.png')
FINAL_LIVE_IMAGE = (
    REPO_ROOT / 'evidence' / 'box_detector_20261201_live'
    / 'top_live_final_1201.png')
LENGTH_M = 0.128
WIDTH_M = 0.086
HEIGHT_M = 0.017
EXPECTED_CENTER = np.array([0.2094, 0.1288, HEIGHT_M])
EXPECTED_YAW_DEG = 1.48
# config/cell_piper_x.yaml registers a top-camera working-plane bias on cell x
# (calib_top_x_bias_20261204, evidence/calibration_20261204_working_plane/).
# The detector and the committed evidence stay raw; the CLI emits the
# corrected target, so the CLI assertions add it.
TOP_X_BIAS_M = 0.027

CAMERA_MATRIX = np.array(
    json.loads((CALIBRATION / 'top_intrinsics_result.json').read_text())['K'])
DISTORTION = np.array(
    json.loads((CALIBRATION / 'top_intrinsics_result.json').read_text())['D'])
CELL_FROM_CAMERA = transform_between(
    load_cell_frame(CONFIG), 'cell', 'camera_color_optical_frame')


def _render(center, yaw, length=LENGTH_M, width=WIDTH_M, height=HEIGHT_M):
    """Render a bright rectangle on a dark, slightly noisy background."""
    import cv2

    homography = projection_homography(
        CAMERA_MATRIX, CELL_FROM_CAMERA, height)
    corners = rectangle_corners(center, yaw, length, width)
    pixels = project_plane_points(corners, homography)
    image = np.full((480, 640), 80, dtype=np.uint8)
    cv2.fillConvexPoly(image, np.round(pixels).astype(np.int32), 210)
    image = cv2.GaussianBlur(image, (3, 3), 0.8)
    noise = np.random.default_rng(7).normal(0.0, 1.5, image.shape)
    return np.clip(image.astype(np.float64) + noise, 0, 255).astype(np.uint8)


def test_homography_round_trips_plane_points():
    homography = projection_homography(
        CAMERA_MATRIX, CELL_FROM_CAMERA, HEIGHT_M)
    inverse = np.linalg.inv(homography)
    points = np.array([[0.18, 0.09], [0.24, 0.09], [0.24, 0.16]])
    pixels = project_plane_points(points, homography)
    mapped = backproject_pixels(pixels, inverse, HEIGHT_M)
    assert mapped[:, :2] == pytest.approx(points, abs=1e-12)
    assert mapped[:, 2] == pytest.approx(np.full(3, HEIGHT_M))


def test_rectangle_rotation_is_right_handed_with_z_up():
    rotation = rectangle_rotation(math.radians(17.0))
    assert np.linalg.det(rotation) == pytest.approx(1.0)
    assert rotation[:, 2] == pytest.approx([0.0, 0.0, 1.0])
    assert rotation[:2, 0] == pytest.approx([
        math.cos(math.radians(17.0)), math.sin(math.radians(17.0))])


def test_synthetic_rectangle_with_a_seed_offset_is_recovered():
    cv2 = pytest.importorskip('cv2')
    true_center = (0.2300, 0.1000)
    true_yaw = math.radians(20.0)
    image = _render(true_center, true_yaw)
    result = detect_known_rectangle(
        image,
        CAMERA_MATRIX,
        CELL_FROM_CAMERA,
        (0.2330, 0.0970),
        math.radians(18.0),
        LENGTH_M,
        WIDTH_M,
        HEIGHT_M,
    )
    assert np.linalg.norm(result.center_m[:2] - true_center) <= 0.003
    assert abs(math.degrees(result.yaw_rad) - 20.0) <= 1.0
    assert max(edge.rms_m for edge in result.edges) <= 0.002
    assert min(edge.inliers for edge in result.edges) >= 50
    assert result.seed_shift_m <= 0.008


def test_recorded_box_frame_is_recovered():
    cv2 = pytest.importorskip('cv2')
    image = cv2.imread(str(IMAGE))
    assert image is not None
    undistorted = cv2.undistort(image, CAMERA_MATRIX, DISTORTION)
    gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
    result = detect_known_rectangle(
        gray,
        CAMERA_MATRIX,
        CELL_FROM_CAMERA,
        EXPECTED_CENTER[:2],
        math.radians(EXPECTED_YAW_DEG),
        LENGTH_M,
        WIDTH_M,
        HEIGHT_M,
    )
    assert np.linalg.norm(result.center_m[:2] - EXPECTED_CENTER[:2]) <= 0.003
    assert abs(result.yaw_deg - EXPECTED_YAW_DEG) <= 1.0
    assert max(edge.rms_m for edge in result.edges) <= 0.0025
    assert min(edge.inliers for edge in result.edges) >= 35
    assert result.reprojection_rms_px <= 1.0
    assert result.transform[2, 2] == pytest.approx(1.0)


def test_recorded_box_frame_refines_a_small_seed_offset():
    cv2 = pytest.importorskip('cv2')
    image = cv2.imread(str(IMAGE))
    assert image is not None
    undistorted = cv2.undistort(image, CAMERA_MATRIX, DISTORTION)
    gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
    result = detect_known_rectangle(
        gray,
        CAMERA_MATRIX,
        CELL_FROM_CAMERA,
        (EXPECTED_CENTER[0] + 0.003, EXPECTED_CENTER[1]),
        math.radians(EXPECTED_YAW_DEG),
        LENGTH_M,
        WIDTH_M,
        HEIGHT_M,
    )
    assert np.linalg.norm(result.center_m[:2] - EXPECTED_CENTER[:2]) <= 0.004
    assert abs(result.yaw_deg - EXPECTED_YAW_DEG) <= 1.5


def test_blank_image_is_rejected():
    image = np.full((480, 640), 80, dtype=np.uint8)
    with pytest.raises(RectangleError, match='not straight|contrast|inliers'):
        detect_known_rectangle(
            image, CAMERA_MATRIX, CELL_FROM_CAMERA,
            EXPECTED_CENTER[:2], math.radians(EXPECTED_YAW_DEG),
            LENGTH_M, WIDTH_M, HEIGHT_M)


def test_far_seed_is_rejected():
    image = np.full((480, 640), 80, dtype=np.uint8)
    with pytest.raises(RectangleError, match='not straight|contrast|inliers'):
        detect_known_rectangle(
            image, CAMERA_MATRIX, CELL_FROM_CAMERA,
            (EXPECTED_CENTER[0] + 0.05, EXPECTED_CENTER[1]),
            math.radians(EXPECTED_YAW_DEG), LENGTH_M, WIDTH_M, HEIGHT_M)


def test_invalid_inputs_are_rejected():
    image = np.zeros((480, 640), dtype=np.uint8)
    with pytest.raises(RectangleError, match='positive'):
        detect_known_rectangle(
            image, CAMERA_MATRIX, CELL_FROM_CAMERA,
            EXPECTED_CENTER[:2], 0.0, 0.0, WIDTH_M, HEIGHT_M)
    with pytest.raises(RectangleError, match='finite'):
        detect_known_rectangle(
            image, np.full((3, 3), np.nan), CELL_FROM_CAMERA,
            EXPECTED_CENTER[:2], 0.0, LENGTH_M, WIDTH_M, HEIGHT_M)
    with pytest.raises(RectangleError, match='2-D'):
        detect_known_rectangle(
            np.zeros((480, 640, 3), dtype=np.uint8), CAMERA_MATRIX,
            CELL_FROM_CAMERA, EXPECTED_CENTER[:2], 0.0, LENGTH_M, WIDTH_M,
            HEIGHT_M)


def test_cli_emits_a_cell_target_compatible_json():
    completed = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / 'scripts' / 'box_target.py'),
            '--image', str(IMAGE),
            '--expected', '0.2094', '0.1288', '1.48',
            '--json',
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    assert payload['frame_id'] == 'known_rectangle'
    assert payload['samples'] == 1
    assert payload['center_m'][:2] == pytest.approx(
        EXPECTED_CENTER[:2] + [TOP_X_BIAS_M, 0.0], abs=0.003)
    assert payload['yaw_deg'] == pytest.approx(EXPECTED_YAW_DEG, abs=1.0)
    transform = np.array(payload['transform'])
    assert transform.shape == (4, 4)
    assert transform[3] == pytest.approx([0.0, 0.0, 0.0, 1.0])
    assert transform[:3, 3] == pytest.approx(payload['center_m'])
    assert payload['view_bias_m'] == pytest.approx([TOP_X_BIAS_M, 0.0, 0.0])
    rotation = transform[:3, :3]
    assert np.linalg.det(rotation) == pytest.approx(1.0)
    assert rotation.T @ rotation == pytest.approx(np.eye(3), abs=1e-9)


def test_committed_evidence_matches_the_detector():
    """The raw detector still reproduces the 2026-12-01 committed evidence.

    The CLI emits the corrected target, so the registered bias is subtracted
    before the comparison. The seed stays in the raw detector frame: the
    bias is applied to the emitted document, not to the detection geometry,
    and the single-seed fit only converges within ~2-3 mm of the raw pose.
    """
    evidence = REPO_ROOT / 'evidence' / 'box_detector_20261201' / 'results.json'
    if not evidence.exists():
        pytest.skip('detector evidence bundle not present')
    payload = json.loads(evidence.read_text(encoding='utf-8'))
    completed = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / 'scripts' / 'box_target.py'),
            '--image', str(IMAGE),
            '--expected', '0.2094', '0.1288', '1.48',
            '--json',
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert completed.returncode == 0, completed.stderr
    fresh = json.loads(completed.stdout)
    assert np.linalg.norm(
        np.array(fresh['center_m'][:2])
        - np.array(payload['center_m'][:2])
        - np.array([TOP_X_BIAS_M, 0.0])
    ) <= 0.001
    assert abs(fresh['yaw_deg'] - payload['yaw_deg']) <= 0.2


def _gray(path):
    cv2 = pytest.importorskip('cv2')
    image = cv2.imread(str(path))
    assert image is not None
    return cv2.cvtColor(
        cv2.undistort(image, CAMERA_MATRIX, DISTORTION), cv2.COLOR_BGR2GRAY)


def _search(path):
    return box_target.search_known_rectangle(
        _gray(path), CAMERA_MATRIX, CELL_FROM_CAMERA,
        LENGTH_M, WIDTH_M, HEIGHT_M)


def _angle_difference(first, second):
    return (first - second + 180.0) % 360.0 - 180.0


def test_search_recovers_the_recorded_frame():
    result, candidate = _search(IMAGE)
    assert candidate.score > 0.15
    assert np.linalg.norm(result.center_m[:2] - EXPECTED_CENTER[:2]) <= 0.005
    assert abs(_angle_difference(result.yaw_deg, EXPECTED_YAW_DEG)) <= 3.0
    assert max(edge.rms_m for edge in result.edges) <= 0.003


def test_search_recovers_the_live_frame():
    if not LIVE_IMAGE.exists():
        pytest.skip('live top-camera frame not present')
    result, candidate = _search(LIVE_IMAGE)
    expected_center = np.array([0.2492, 0.2142])
    assert candidate.score > 0.15
    assert np.linalg.norm(result.center_m[:2] - expected_center) <= 0.005
    assert abs(_angle_difference(result.yaw_deg, -4.4)) <= 3.0


def test_search_recovers_the_moved_live_frame():
    if not MOVED_LIVE_IMAGE.exists():
        pytest.skip('moved-tray live frame not present')
    result, candidate = _search(MOVED_LIVE_IMAGE)
    expected_center = np.array([0.2039, 0.1019])
    assert candidate.score > 0.4
    assert np.linalg.norm(result.center_m[:2] - expected_center) <= 0.005
    assert abs(_angle_difference(result.yaw_deg, -1.2)) <= 3.0


def test_search_recovers_the_final_live_frame():
    if not FINAL_LIVE_IMAGE.exists():
        pytest.skip('final live frame not present')
    result, candidate = _search(FINAL_LIVE_IMAGE)
    expected_center = np.array([0.2044, 0.1018])
    assert candidate.score > 0.4
    assert np.linalg.norm(result.center_m[:2] - expected_center) <= 0.005
    assert abs(_angle_difference(result.yaw_deg, -1.0)) <= 3.0
    assert max(edge.rms_m for edge in result.edges) <= 0.0015


def test_search_recovers_an_off_center_synthetic():
    pytest.importorskip('cv2')
    true_center = np.array([0.235, 0.060])
    true_yaw = math.radians(32.0)
    image = _render(true_center, true_yaw)
    result, candidate = box_target.search_known_rectangle(
        image, CAMERA_MATRIX, CELL_FROM_CAMERA,
        LENGTH_M, WIDTH_M, HEIGHT_M)
    assert candidate.score > 0.15
    assert np.linalg.norm(result.center_m[:2] - true_center) <= 0.005
    assert abs(_angle_difference(result.yaw_deg, 32.0)) <= 3.0


def test_search_rejects_a_blank_image():
    pytest.importorskip('cv2')
    image = np.full((480, 640), 80, dtype=np.uint8)
    with pytest.raises(RectangleError):
        box_target.search_known_rectangle(
            image, CAMERA_MATRIX, CELL_FROM_CAMERA,
            LENGTH_M, WIDTH_M, HEIGHT_M)


def test_search_cli_without_a_seed():
    completed = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / 'scripts' / 'box_target.py'),
            '--image', str(IMAGE),
            '--json',
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert completed.returncode == 0, completed.stderr
    payload = json.loads(completed.stdout)
    assert payload['mode'] == 'search'
    assert payload['search_score'] is not None
    assert payload['center_m'][:2] == pytest.approx(
        EXPECTED_CENTER[:2] + [TOP_X_BIAS_M, 0.0], abs=0.005)
    assert payload['yaw_deg'] == pytest.approx(EXPECTED_YAW_DEG, abs=3.0)


def _reference_sample_edge(image, start, end, normal, search_px, samples):
    """The pre-vectorisation loop, kept here as an equivalence oracle."""
    from jcheng_perception_core.known_rectangle import _bilinear

    start = np.asarray(start, dtype=np.float64)
    end = np.asarray(end, dtype=np.float64)
    direction = end - start
    length = float(np.linalg.norm(direction))
    direction /= length
    normal = np.asarray(normal, dtype=np.float64)
    normal /= float(np.linalg.norm(normal))
    offsets = np.arange(-int(search_px), int(search_px) + 1, dtype=np.float64)
    pixels = []
    gradients = []
    for fraction in np.linspace(0.08, 0.92, int(samples)):
        base = start + direction * (fraction * length)
        coordinates = base + np.outer(offsets, normal)
        values = np.array([_bilinear(image, x, y) for x, y in coordinates])
        if not np.any(np.isfinite(values)):
            continue
        gradient = np.gradient(values)
        gradient[~np.isfinite(gradient)] = 0.0
        index = int(np.argmax(np.abs(gradient)))
        if index == 0 or index == len(gradient) - 1:
            continue
        pixels.append(coordinates[index])
        gradients.append(float(gradient[index]))
    return np.array(pixels), np.array(gradients)


def test_bilinear_grid_matches_the_scalar_sampler():
    from jcheng_perception_core.known_rectangle import (
        _bilinear,
        _bilinear_grid,
    )

    rng = np.random.default_rng(7)
    image = rng.random((37, 53))
    xs = rng.uniform(-3.0, 56.0, 400)
    ys = rng.uniform(-3.0, 40.0, 400)
    expected = np.array([_bilinear(image, x, y) for x, y in zip(xs, ys)])
    actual = _bilinear_grid(image, xs, ys)
    assert np.array_equal(np.isnan(expected), np.isnan(actual))
    finite = np.isfinite(expected)
    assert np.allclose(actual[finite], expected[finite], rtol=0.0, atol=1e-12)


def test_vectorised_sample_edge_matches_the_loop():
    from jcheng_perception_core.known_rectangle import _sample_edge

    rng = np.random.default_rng(11)
    image = np.zeros((240, 320))
    image[:, :160] = 1.0
    image += rng.normal(0.0, 0.01, image.shape)
    for start, end, normal in (
            ((120.0, 20.0), (200.0, 20.0), (0.0, 1.0)),
            ((40.0, 30.0), (40.0, 200.0), (1.0, 0.0)),
            ((300.0, 40.0), (300.0, 210.0), (-1.0, 0.0))):
        expected_pixels, expected_gradients = _reference_sample_edge(
            image, start, end, normal, 12, 40)
        pixels, gradients = _sample_edge(image, start, end, normal, 12, 40)
        assert np.allclose(pixels, expected_pixels, rtol=0.0, atol=1e-9)
        assert np.allclose(gradients, expected_gradients, rtol=0.0, atol=1e-9)
