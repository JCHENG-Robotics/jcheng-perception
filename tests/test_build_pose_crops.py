"""ROI-crop dataset tests: window choice and coordinate round-trip."""

import json
import sys

import numpy as np
import pytest

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import build_pose_crops  # noqa: E402

CORNERS = np.array([[362.0, 206.0], [413.0, 207.0],
                    [423.0, 269.0], [365.0, 268.0]])


def write_case(tmp_path):
    import cv2

    image = np.zeros((480, 640, 3), np.uint8)
    image[:, :] = (140, 175, 200)
    cv2.fillPoly(image, [CORNERS.astype(np.int32)], (240, 240, 225))
    image_path = tmp_path / 'frame_0001.png'
    cv2.imwrite(str(image_path), image)
    labels_path = tmp_path / 'labels.jsonl'
    labels_path.write_text(json.dumps({
        'name': 'frame_0001',
        'split': 'train',
        'image': str(image_path),
        'corners_raw_px': CORNERS.tolist(),
        'corners_px': CORNERS.tolist(),
        'center_m': [0.24, 0.12, 0.017],
        'yaw_rad': -0.1,
        'length_m': 0.128,
        'width_m': 0.086,
        'height_m': 0.017,
        'source': 'synthetic',
        'visible': [True, True, True, True],
        'quality': {},
    }) + '\n', encoding='utf-8')
    return labels_path


def test_crop_record_maps_corners_back(tmp_path):
    labels_path = write_case(tmp_path)
    record = json.loads(labels_path.read_text(encoding='utf-8'))
    crop, line, crop_map = build_pose_crops.crop_record(
        record, 2.5, 96, 320, 640)
    assert crop.shape == (640, 640, 3)
    fields = [float(value) for value in line.split()[1:]]
    side = float(crop_map['side'])
    restored = np.array([
        [crop_map['x0'] + fields[4 + 3 * index] * side,
         crop_map['y0'] + fields[4 + 3 * index + 1] * side]
        for index in range(4)])
    assert np.allclose(restored, CORNERS, atol=1e-5)
    # 61 x 63 px box -> 2.5x = 157.5, rounded to 158 px.
    assert crop_map['side'] == 158


def test_main_writes_the_dataset_layout(tmp_path):
    labels_path = write_case(tmp_path)
    out = tmp_path / 'crop'
    build_pose_crops.main([
        '--labels', str(labels_path), '--out', str(out),
        '--scale', '2.5', '--size', '256'])
    assert (out / 'data.yaml').read_text(encoding='utf-8').count(
        'kpt_shape: [4, 3]') == 1
    assert (out / 'images' / 'train' / 'frame_0001.png').exists()
    label = (out / 'labels' / 'train' / 'frame_0001.txt').read_text(
        encoding='utf-8').split()
    assert len(label) == 5 + 4 * 3
    manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
    assert manifest['counts']['train'] == 1
    assert sum(manifest['counts'].values()) == 1
    assert manifest['crop']['size'] == 256


def test_rejects_bad_scale(tmp_path):
    labels_path = write_case(tmp_path)
    with pytest.raises(SystemExit):
        build_pose_crops.main([
            '--labels', str(labels_path), '--out', str(tmp_path / 'crop'),
            '--scale', '0'])
