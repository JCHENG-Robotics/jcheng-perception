"""Servo observation tests: config, synthetic top/wrist geometry, fusion."""

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from jcheng_perception_core.cell_frame import load_cell_frame, transform_between
from jcheng_perception_core.known_rectangle import projection_homography
from jcheng_perception_core.servo_observation import (
    ServoObservationError,
    fuse_servo_target,
    load_servo_configs,
    make_observation,
    top_observation,
    wrist_observation,
)
from jcheng_perception_core.types import Phase, Role

ROOT = Path(__file__).resolve().parents[1]
SERVO_CONFIG = ROOT / "config" / "servo_fusion.yaml"
CELL_CONFIG = ROOT / "config" / "cell_piper_x.yaml"
HEIGHT = 0.017
LENGTH, WIDTH = 0.128, 0.086


def _draw_rect(image, camera_matrix, cell_from_camera, center, yaw,
               length=LENGTH, width=WIDTH, color=(245, 235, 230),
               offset_x=0.0, offset_y=0.0):
    homography = projection_homography(camera_matrix, cell_from_camera, HEIGHT)
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.array([
        [-length / 2, -width / 2], [length / 2, -width / 2],
        [length / 2, width / 2], [-length / 2, width / 2]])
    corners = corners @ np.array([[c, -s], [s, c]]).T
    corners += np.asarray(center[:2]) + [offset_x, offset_y]
    query = np.column_stack([corners, np.ones(4)]) @ homography.T
    pixels = query[:, :2] / query[:, 2:3]
    cv2.fillConvexPoly(image, pixels.astype(np.int32), color)
    return image


def _render_rect(camera_matrix, cell_from_camera, center, yaw,
                 length=LENGTH, width=WIDTH):
    image = np.full((480, 640, 3), (140, 170, 200), np.uint8)
    return _draw_rect(image, camera_matrix, cell_from_camera, center, yaw,
                      length, width)


def test_servo_config_loads_both_roles() -> None:
    specs, fusion = load_servo_configs(SERVO_CONFIG)
    assert set(specs) == {"top_335l", "wrist_305"}
    assert specs["top_335l"].role is Role.EXTERNAL
    assert specs["wrist_305"].role is Role.WRIST
    assert fusion.target_frame == "cell"


def test_top_observation_excludes_a_bluish_white_background() -> None:
    """The top ROI must exclude the desk/monitor background at |y| > 0.15."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    image = _render_rect(
        spec.intrinsics, cell_from_camera, [0.30, 0.25, HEIGHT], 0.0,
        length=0.22, width=0.12)
    _draw_rect(
        image, spec.intrinsics, cell_from_camera, [0.30, 0.00, HEIGHT], 0.0)
    observation = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
    )
    assert observation.position_base[1] < 0.05


def test_top_observation_recovers_a_synthetic_plane_rect() -> None:
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.05, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    observation = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
    )
    error = np.linalg.norm(observation.position_base - center)
    assert error <= 0.005, error
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    # The top view's pixel min-area rect is a coarse yaw producer; the wrist
    # refines it in the FINE phase.
    assert abs(observed_yaw - yaw) <= math.radians(10.0)


def test_top_observation_recovers_yaw_under_a_gripper_occlusion() -> None:
    """The far rim is hidden and a side-wall sliver extends the colour blob."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.03, HEIGHT])
    yaw = math.radians(5.0)
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    # A translucent side-wall sliver along a long edge widens the blob.
    _draw_rect(image, spec.intrinsics, cell_from_camera, center, yaw,
               length=LENGTH, width=WIDTH + 0.030, offset_y=0.015,
               color=(235, 225, 220))
    # The gripper plate hides the far end of the tray.
    _draw_rect(image, spec.intrinsics, cell_from_camera, center, yaw,
               length=0.030, width=WIDTH + 0.010,
               offset_x=-LENGTH / 2 + 0.012, color=(25, 25, 28))
    observation = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
    )
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    assert abs(observed_yaw - yaw) <= math.radians(3.0)
    assert np.linalg.norm(observation.position_base - center) <= 0.025


def _plane_depth_image(shape, intrinsics, cell_from_camera, height):
    """Camera-frame z (metres) of the tray plane for every pixel."""
    transform = np.asarray(cell_from_camera, dtype=np.float64)
    matrix = np.asarray(intrinsics, dtype=np.float64)
    rows, cols = shape
    us, vs = np.meshgrid(np.arange(cols, dtype=np.float64),
                         np.arange(rows, dtype=np.float64))
    directions = np.stack([
        (us - matrix[0, 2]) / matrix[0, 0],
        (vs - matrix[1, 2]) / matrix[1, 1],
        np.ones_like(us)], axis=-1)
    rays = directions @ transform[:3, :3].T          # cell-frame direction
    origin = transform[:3, 3]
    scale = (height - origin[2]) / rays[..., 2]
    return scale                                     # camera-frame z = s


def test_wrist_observation_recovers_a_synthetic_plane_rect() -> None:
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    depth = np.full((480, 640), 0.383 / 0.001, dtype=np.float32)
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
    )
    error = np.linalg.norm(observation.position_base - center)
    assert error <= 0.003, error
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    assert abs(observed_yaw - yaw) <= math.radians(1.0)


def test_wrist_observation_uses_the_tray_plane_when_corners_hit_the_gripper() -> None:
    """A near gripper jaw must not lift the tray target off its plane."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    depth = np.full((480, 640), 0.383 / 0.001, dtype=np.float32)
    homography = projection_homography(spec.intrinsics, cell_from_camera, HEIGHT)
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.array([
        [-LENGTH / 2, -WIDTH / 2], [LENGTH / 2, -WIDTH / 2],
        [LENGTH / 2, WIDTH / 2], [-LENGTH / 2, WIDTH / 2]])
    corners = corners @ np.array([[c, -s], [s, c]]).T + center[:2]
    query = np.column_stack([corners, np.ones(4)]) @ homography.T
    pixels = query[:, :2] / query[:, 2:3]
    # The two near corners hit the gripper jaws at 100 mm instead of the tray.
    for u, v in pixels[2:]:
        x, y = int(round(u)), int(round(v))
        depth[y - 2:y + 3, x - 2:x + 3] = 0.100 / 0.001
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
    )
    # The inset grid lands on the tray top, so the plane fit is used and the
    # two gripper corners are projected onto it instead of pulling the target.
    assert abs(observation.position_base[2] - HEIGHT) <= 0.005
    assert observation.detection_score == 0.9
    assert np.linalg.norm(observation.position_base - center) <= 0.003


def test_wrist_observation_yaw_uses_the_cell_plane_on_an_oblique_view() -> None:
    """A pixel-space rect can swap the tray length and width on an oblique view."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    top = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.03, HEIGHT])
    yaw = math.radians(5.0)
    image = _render_rect(top.intrinsics, cell_from_camera, center, yaw)
    # A translucent side-wall sliver, as seen from the wrist, widens the blob.
    _draw_rect(image, top.intrinsics, cell_from_camera, center, yaw,
               length=LENGTH, width=WIDTH + 0.030, offset_y=0.015,
               color=(235, 225, 220))
    depth = (_plane_depth_image((480, 640), top.intrinsics,
                                cell_from_camera, HEIGHT)
             / 0.001).astype(np.float32)
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=top.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
    )
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    assert abs(observed_yaw - yaw) <= math.radians(2.0)
    assert np.linalg.norm(observation.position_base - center) <= 0.03


def test_wrist_observation_votes_the_long_axis_on_a_short_visible_band() -> None:
    """A visible band shorter than the 86 mm width must not flip the yaw."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    # 50 deg puts the representative four-fold vote on the short axis, so the
    # known-width rule has to add the 90 deg term.
    yaw = math.radians(50.0)
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    # A dark on-plane plate hides the far 64 mm, leaving a 64 x 86 mm band
    # whose visible length is shorter than the tray width.
    _draw_rect(image, spec.intrinsics, cell_from_camera, center, yaw,
               length=0.068, width=WIDTH + 0.030, color=(25, 25, 28),
               offset_x=-0.034 * math.cos(yaw),
               offset_y=-0.034 * math.sin(yaw))
    depth = (_plane_depth_image((480, 640), spec.intrinsics,
                                cell_from_camera, HEIGHT)
             / 0.001).astype(np.float32)
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
    )
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    error = abs(((observed_yaw - yaw + math.pi / 2.0) % math.pi)
                - math.pi / 2.0)
    assert error <= math.radians(5.0), math.degrees(observed_yaw)


def test_wrist_observation_honours_a_long_axis_hint() -> None:
    """The top view's yaw resolves the 90 deg ambiguity of a close view."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    yaw = math.radians(50.0)
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    _draw_rect(image, spec.intrinsics, cell_from_camera, center, yaw,
               length=0.068, width=WIDTH + 0.030, color=(25, 25, 28),
               offset_x=-0.034 * math.cos(yaw),
               offset_y=-0.034 * math.sin(yaw))
    depth = (_plane_depth_image((480, 640), spec.intrinsics,
                                cell_from_camera, HEIGHT)
             / 0.001).astype(np.float32)
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
        long_axis_hint_rad=yaw,
    )
    observed_yaw = math.atan2(
        observation.orientation_base[2], observation.orientation_base[3]) * 2.0
    error = abs(((observed_yaw - yaw + math.pi / 2.0) % math.pi)
                - math.pi / 2.0)
    assert error <= math.radians(5.0), math.degrees(observed_yaw)


def test_top_observation_uses_a_position_prior() -> None:
    """A same-sized white blob elsewhere must not win over the tray."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.05, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    # A translucent side-wall sliver inflates the true tray footprint.
    _draw_rect(image, spec.intrinsics, cell_from_camera, center, yaw,
               length=LENGTH, width=WIDTH + 0.030, offset_y=0.015,
               color=(235, 225, 220))
    # A second, exactly tray-sized white connector elsewhere in the ROI wins
    # the nominal-size score when there is no prior.
    false_center = np.array([0.20, -0.10, HEIGHT])
    _draw_rect(image, spec.intrinsics, cell_from_camera, false_center, 0.0)
    without = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
    )
    assert np.linalg.norm(without.position_base - false_center) <= 0.01
    with_prior = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
        position_prior=center[:2],
    )
    assert np.linalg.norm(with_prior.position_base - center) <= 0.02


def test_top_observation_ignores_a_larger_keyboard_blob() -> None:
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.05, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    # A larger white keyboard-like blob must not win over the 128 x 86 tray.
    _draw_rect(image, spec.intrinsics, cell_from_camera,
               (0.10, 0.20, HEIGHT), 0.0, 0.30, 0.15)
    observation = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
    )
    assert np.linalg.norm(observation.position_base - center) <= 0.005


def test_align_long_axis_swaps_only_for_a_ninety_degree_ambiguity() -> None:
    from jcheng_perception_core.servo_observation import align_long_axis

    assert abs(align_long_axis(0.0, 0.10)) < 1e-12
    assert abs(align_long_axis(0.0, 0.10 + math.pi / 2.0)
               - math.pi / 2.0) < 1e-12
    # -40 deg is the short axis of a 50 deg tray; the hint swaps it.
    assert abs(align_long_axis(math.radians(-40.0), math.radians(50.0))
               - math.radians(50.0)) < 1e-9


def test_border_segment_only_flags_runs_between_border_endpoints() -> None:
    from jcheng_perception_core.servo_observation import _border_segment

    shape = (480, 640)
    assert _border_segment((10, 0), (600, 0), shape, 2.0)
    assert not _border_segment((10, 20), (600, 20), shape, 2.0)
    assert not _border_segment((10, 0), (10, 300), shape, 2.0)


def test_fusion_rejects_views_that_disagree() -> None:
    specs, fusion = load_servo_configs(SERVO_CONFIG)
    top = make_observation(
        camera_id="top_335l", role=Role.EXTERNAL,
        position_m=[0.300, 0.000, HEIGHT], yaw_rad=0.0,
        sigma_xy_m=0.004, sigma_z_m=0.005, capture_ns=100,
        frame_id_camera="camera_color_optical_frame",
    )
    wrist = make_observation(
        camera_id="wrist_305", role=Role.WRIST,
        position_m=[0.500, 0.000, HEIGHT], yaw_rad=0.0,
        sigma_xy_m=0.002, sigma_z_m=0.003, capture_ns=110,
        frame_id_camera="wrist_camera_color_optical_frame",
    )
    with pytest.raises(ServoObservationError, match="views disagree"):
        fuse_servo_target([top, wrist], specs, fusion, phase=Phase.FINE)


def test_fuse_servo_target_combines_the_views() -> None:
    specs, fusion = load_servo_configs(SERVO_CONFIG)
    top = make_observation(
        camera_id="top_335l", role=Role.EXTERNAL,
        position_m=[0.300, 0.000, HEIGHT], yaw_rad=0.10,
        sigma_xy_m=0.004, sigma_z_m=0.005, capture_ns=100,
        frame_id_camera="camera_color_optical_frame",
    )
    wrist = make_observation(
        camera_id="wrist_305", role=Role.WRIST,
        position_m=[0.303, 0.001, HEIGHT], yaw_rad=0.12,
        sigma_xy_m=0.002, sigma_z_m=0.003, capture_ns=110,
        frame_id_camera="wrist_camera_color_optical_frame",
    )
    payload = fuse_servo_target([top, wrist], specs, fusion, phase=Phase.FINE)
    assert payload is not None
    assert payload["schema"] == "jcheng.perception.servo_target.v1"
    assert payload["frame"] == "cell"
    assert abs(sum(payload["weights"].values()) - 1.0) < 1e-9
    assert set(payload["sources"]) == {"top_335l", "wrist_305"}
    # The wrist has the FINE prior; the fused point sits near its measurement.
    assert payload["position"][0] > 0.301
    assert payload["position"][0] < 0.303
    assert abs(payload["yaw_deg"] - math.degrees(0.12)) < 2.0


def test_fuse_servo_target_accepts_a_rectangle_yaw_flip() -> None:
    """A rectangular tray's yaw is defined modulo pi, not 2*pi."""
    specs, fusion = load_servo_configs(SERVO_CONFIG)
    top = make_observation(
        camera_id="top_335l", role=Role.EXTERNAL,
        position_m=[0.300, 0.000, HEIGHT], yaw_rad=0.0,
        sigma_xy_m=0.004, sigma_z_m=0.005, capture_ns=100,
        frame_id_camera="camera_color_optical_frame",
    )
    wrist = make_observation(
        camera_id="wrist_305", role=Role.WRIST,
        position_m=[0.303, 0.001, HEIGHT], yaw_rad=math.pi - 0.02,
        sigma_xy_m=0.002, sigma_z_m=0.003, capture_ns=110,
        frame_id_camera="wrist_camera_color_optical_frame",
    )
    payload = fuse_servo_target([top, wrist], specs, fusion, phase=Phase.FINE)
    assert payload is not None
    # The external view supplies the rectangle yaw; the wrist only the
    # fine position. A ~pi wrist flip must not rotate the tool by pi.
    assert abs(payload["yaw_deg"]) < 2.0
    yaw_error = abs(
        ((math.radians(payload["yaw_deg"]) + math.pi / 2.0) % math.pi)
        - math.pi / 2.0)
    assert yaw_error < math.radians(2.0)


def test_top_observation_falls_back_when_the_prior_is_stale() -> None:
    """A prior outside the crop radius must not starve the detector.

    The 2026-12-03 P4 attempt lost the tray because the last target was
    0.24 m from the re-placed tray and the ±0.09 m prior window excluded it.
    """
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["top_335l"]
    cell_from_camera = transform_between(
        load_cell_frame(CELL_CONFIG), "cell", "camera_color_optical_frame")
    center = np.array([0.30, 0.05, HEIGHT])
    image = _render_rect(spec.intrinsics, cell_from_camera, center, 0.10)
    stale_prior = np.array([0.30, -0.12])  # 0.17 m away, outside the window
    observation = top_observation(
        image,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        height_m=HEIGHT,
        position_prior=stale_prior,
    )
    assert np.linalg.norm(observation.position_base - center) <= 0.01


def test_corner_depth_rejects_sentinels_and_out_of_frame_corners() -> None:
    from jcheng_perception_core.servo_observation import _sample_corner_depth

    depth = np.full((480, 640), 1572.0, dtype=np.float32)
    assert _sample_corner_depth(depth, 320, 240, 0.0001) == pytest.approx(0.1572)
    # A corner outside the frame must not read almost a whole column through
    # Python's negative slicing (the old depth[0:-k] bug).
    assert math.isnan(_sample_corner_depth(depth, -5.0, 240.0, 0.0001))
    assert math.isnan(_sample_corner_depth(depth, 320.0, -8.0, 0.0001))
    assert math.isnan(_sample_corner_depth(depth, 320.0, 480.0, 0.0001))
    # The Orbbec invalid sentinel is not a measurement.
    sentinel = np.full((480, 640), 65535.0, dtype=np.float32)
    assert math.isnan(_sample_corner_depth(sentinel, 320, 240, 0.0001))
    # Mixed sentinel + valid samples: the median comes from the valid ones.
    mixed = np.full((480, 640), 65535.0, dtype=np.float32)
    mixed[238:243, 318:323] = 1572.0
    mixed[238, 318] = 65535.0
    assert _sample_corner_depth(mixed, 320, 240, 0.0001) == pytest.approx(0.1572)


def test_plane_corners_round_trip_through_the_projection_homography() -> None:
    from jcheng_perception_core.servo_observation import _plane_corners

    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.diag([1.0, -1.0, -1.0, 1.0])
    cell_from_camera[:3, 3] = [0.30, 0.0, 0.40]
    homography = projection_homography(spec.intrinsics, cell_from_camera, HEIGHT)
    corners = np.array([[0.25, -0.04], [0.35, -0.04],
                        [0.35, 0.04], [0.25, 0.04]])
    query = np.column_stack([corners, np.ones(4)]) @ homography.T
    pixels = query[:, :2] / query[:, 2:3]
    recovered = _plane_corners(pixels, np.linalg.inv(homography))
    assert np.allclose(recovered, corners, atol=1e-6)

def test_wrist_observation_fits_the_plane_of_a_grid_tray() -> None:
    """A recessed grid (reagent tray) must not force the monocular fallback."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    yaw = 0.10
    image = _render_rect(spec.intrinsics, cell_from_camera, center, yaw)
    depth = np.full((480, 640), 0.383 / 0.001, dtype=np.float32)
    homography = projection_homography(spec.intrinsics, cell_from_camera, HEIGHT)
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.array([
        [-LENGTH / 2, -WIDTH / 2], [LENGTH / 2, -WIDTH / 2],
        [LENGTH / 2, WIDTH / 2], [-LENGTH / 2, WIDTH / 2]])
    corners = corners @ np.array([[c, -s], [s, c]]).T + center[:2]
    query = np.column_stack([corners, np.ones(4)]) @ homography.T
    pixels = query[:, :2] / query[:, 2:3]
    # 3x3 recessed cells 15 mm below the rim, inside the tray rectangle.
    for i in range(1, 8):
        for j in range(1, 8):
            if (i + j) % 2:
                continue
            u = pixels[:, 0].mean() + (i - 4) * 12.0
            v = pixels[:, 1].mean() + (j - 4) * 12.0
            x, y = int(round(u)), int(round(v))
            depth[max(0, y - 3):y + 4, max(0, x - 3):x + 4] = 0.398 / 0.001
    observation = wrist_observation(
        image,
        depth,
        camera_matrix=spec.intrinsics,
        distortion=np.zeros(5),
        cell_from_camera=cell_from_camera,
        depth_scale_m=0.001,
        height_m=HEIGHT,
    )
    assert observation.detection_score == 0.9
    assert abs(observation.position_base[2] - HEIGHT) <= 0.005
    assert np.linalg.norm(observation.position_base - center) <= 0.006


def test_wrist_observation_rejects_a_view_without_a_depth_plane() -> None:
    """No usable depth plane is a rejected view, not a monocular target."""
    specs, _ = load_servo_configs(SERVO_CONFIG)
    spec = specs["wrist_305"]
    cell_from_camera = np.array([
        [1.0, 0.0, 0.0, 0.30],
        [0.0, -1.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.40],
        [0.0, 0.0, 0.0, 1.0],
    ])
    center = np.array([0.30, 0.00, HEIGHT])
    image = _render_rect(spec.intrinsics, cell_from_camera, center, 0.10)
    with pytest.raises(ServoObservationError, match="refusing the monocular"):
        wrist_observation(
            image,
            np.zeros((480, 640), np.float32),
            camera_matrix=spec.intrinsics,
            distortion=np.zeros(5),
            cell_from_camera=cell_from_camera,
            depth_scale_m=0.001,
            height_m=HEIGHT,
        )
