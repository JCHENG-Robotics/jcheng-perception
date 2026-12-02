"""Auto-label tests: corner projection, visibility, YOLO-pose label layout."""

import argparse
import math
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT
from jcheng_perception_core.track_eval import undistorted_corners

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import auto_label_keypoints as labels  # noqa: E402

K = np.array([
    [366.482, 0.0, 322.811],
    [0.0, 369.152, 249.110],
    [0.0, 0.0, 1.0],
])
D = np.array([-0.0527, 0.3484, -0.0005, 0.0006, -1.1435]).reshape(1, -1)
CELL_FROM_CAMERA = np.array([
    [1.0, 0.0, 0.0, 0.150],
    [0.0, -1.0, 0.0, 0.000],
    [0.0, 0.0, -1.0, 0.550],
    [0.0, 0.0, 0.0, 1.0],
])
HEIGHT = 0.017
CENTRE = np.array([0.240, 0.120, HEIGHT])
YAW = math.radians(-6.0)


def args(**overrides):
    values = dict(
        length_m=0.128, width_m=0.086, height_m=HEIGHT,
        max_edge_rms_mm=2.0, min_edge_rms_mm=0.0, max_reproj_px=1.5,
        min_inliers=30, min_white_fraction=0.5,
    )
    values.update(overrides)
    return argparse.Namespace(**values)


def detection(**overrides):
    values = {
        'center_m': CENTRE.tolist(),
        'yaw_deg': math.degrees(YAW),
        'dimensions_m': [0.128, 0.086],
        'edge_rms_mm': 0.7,
        'edge_max_mm': 1.2,
        'reprojection_rms_px': 0.3,
        'inliers': [50, 45],
        'mode': 'search',
        'seed_shift_mm': 4.0,
        'search_score': 0.4,
    }
    values.update(overrides)
    return values


def scene(occlude=None):
    import cv2

    image = np.zeros((480, 640, 3), np.uint8)
    image[:, :] = (140, 175, 200)  # tan table in BGR
    corner_pixels = labels.raw_corners(
        CENTRE, YAW, 0.128, 0.086, HEIGHT, K, D, CELL_FROM_CAMERA)
    cv2.fillPoly(image, [corner_pixels.astype(np.int32)], (240, 240, 225))
    if occlude is not None:
        x, y = corner_pixels[occlude]
        cv2.rectangle(image, (int(x) - 14, int(y) - 14),
                      (int(x) + 14, int(y) + 14), (20, 20, 20), -1)
    return image, corner_pixels


def test_raw_corners_round_trip_through_undistortion():
    import cv2

    raw = labels.raw_corners(
        CENTRE, YAW, 0.128, 0.086, HEIGHT, K, D, CELL_FROM_CAMERA)
    undistorted = undistorted_corners(
        CENTRE, YAW, 0.128, 0.086, HEIGHT, K, CELL_FROM_CAMERA)
    ideal = cv2.undistortPoints(raw.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    projected = np.column_stack([ideal, np.ones(4)]) @ K.T
    projected = projected[:, :2] / projected[:, 2:3]
    assert np.allclose(projected, undistorted, atol=0.01)


def test_build_label_accepts_a_clean_frame(tmp_path):
    image, _ = scene()
    path = tmp_path / 'frame_0001.png'
    import cv2
    cv2.imwrite(str(path), image)
    label, fraction, reason = labels.build_label(
        'frame_0001', 'train', str(path), detection(), args(), K, D,
        CELL_FROM_CAMERA)
    assert label is not None, reason
    assert fraction > 0.9
    assert label.visible == (True, True, True, True)
    assert min(label.quality['corner_tray_fraction']) > 0.9
    assert label.source == 'known_rectangle_search'
    assert label.quality['white_fraction'] == pytest.approx(fraction)


def test_build_label_keeps_all_corners_when_one_is_covered(tmp_path):
    image, _ = scene(occlude=0)
    path = tmp_path / 'frame_0001.png'
    import cv2
    cv2.imwrite(str(path), image)
    label, _, reason = labels.build_label(
        'frame_0001', 'train', str(path), detection(), args(), K, D,
        CELL_FROM_CAMERA)
    assert label is not None, reason
    # The geometric rectangle is still labelled; the covered corner is only a
    # review hint, not a hidden keypoint.
    assert label.visible == (True, True, True, True)
    assert label.quality['corner_tray_fraction'][0] < 0.5
    assert min(label.quality['corner_tray_fraction'][1:]) > 0.5


def test_build_label_rejects_a_non_tray_frame(tmp_path):
    image, _ = scene()
    image[:, :] = (40, 90, 160)  # brown fixture, not the tray
    path = tmp_path / 'frame_0001.png'
    import cv2
    cv2.imwrite(str(path), image)
    label, fraction, reason = labels.build_label(
        'frame_0001', 'train', str(path), detection(), args(), K, D,
        CELL_FROM_CAMERA)
    assert label is None
    assert fraction < 0.5
    assert 'tray fraction' in reason


def test_quality_gate_rejects_weak_fits():
    assert labels.quality_gate(detection(), args()) == (True, 'ok')
    assert labels.quality_gate(
        detection(edge_rms_mm=3.0), args())[0] is False
    # A zero-RMS fit is a parallel seed (constant offset), not a failure.
    assert labels.quality_gate(
        detection(edge_rms_mm=0.0), args())[0] is True
    assert labels.quality_gate(
        detection(edge_rms_mm=0.0), args(min_edge_rms_mm=0.05))[0] is False
    assert labels.quality_gate(
        detection(reprojection_rms_px=2.0), args())[0] is False
    assert labels.quality_gate(detection(inliers=[50, 10]), args())[0] is False
    assert labels.quality_gate(
        detection(dimensions_m=[0.1, 0.086]), args())[0] is False


def test_canonical_order_starts_topmost_and_runs_clockwise():
    pixels = np.array([[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [0.0, 5.0]])
    assert labels.canonical_corner_order(pixels) == (0, 1, 2, 3)
    # Re-indexing the same quad keeps the cyclic order; it starts at the new
    # array's own topmost corner.
    turned = pixels[[2, 3, 0, 1]]
    assert labels.canonical_corner_order(turned) == (2, 3, 0, 1)


def test_yolo_pose_line_keeps_corner_set_and_visibility():
    from jcheng_perception_core.track_eval import PoseLabel

    _, raw = scene()
    label = PoseLabel(
        name='frame_0001', split='train', center_m=CENTRE, yaw_rad=YAW,
        corners_px=undistorted_corners(
            CENTRE, YAW, 0.128, 0.086, HEIGHT, K, CELL_FROM_CAMERA),
        length_m=0.128, width_m=0.086, height_m=HEIGHT,
        source='known_rectangle_search', visible=(True, True, False, True),
        quality={})
    line = labels.yolo_pose_line(label, raw, 640, 480)
    fields = line.split()
    assert fields[0] == '0'
    assert len(fields) == 5 + 4 * 3
    values = [float(value) for value in fields[1:]]
    coordinates = values[:4] + [value for index, value in enumerate(values[4:])
                                if index % 3 != 2]
    assert all(0.0 <= value <= 1.0 for value in coordinates)
    written = np.array([[values[4 + 3 * index],
                         values[4 + 3 * index + 1]] for index in range(4)])
    expected = raw / np.array([640.0, 480.0])
    written = written[np.lexsort((written[:, 1], written[:, 0]))]
    expected = expected[np.lexsort((expected[:, 1], expected[:, 0]))]
    assert np.allclose(written, expected, atol=2e-5)
    assert sorted(values[4 + 3 * index + 2] for index in range(4)) == [0.0, 2.0, 2.0, 2.0]
