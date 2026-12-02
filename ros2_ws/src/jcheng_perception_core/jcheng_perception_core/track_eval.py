"""Offline scoring of tray pose sources against reference labels (ROS-free).

The servo tracking work needs one reproducible way to compare a target source
(the live colour producer, a colour-seeded edge fit, a segmentation mask, or
the 4-corner keypoint model) with a reference label. Everything here is
expressed in the **undistorted top-camera pixel frame**, which is the frame the
known-rectangle detector works in, plus the cell-frame pose.

The corner score is symmetry-invariant: a rectangular tray is unchanged by a
half turn and by a reflection through its long axis, so the labels and a
prediction are compared under the best of the eight rectangle symmetries. This
scores the geometry the servo loop consumes, not an arbitrary corner naming.
Occluded corners are excluded with the label's visibility flags; a source is
never punished for a corner the image does not show.
"""

from __future__ import annotations

import dataclasses
import math
import numpy as np

from .known_rectangle import (
    project_plane_points,
    projection_homography,
    rectangle_corners,
)

# The tray is 180 deg symmetric; a reflection is also physically the same
# rectangle. The eight symmetries are four cyclic shifts in two directions.
_SYMMETRIES = tuple(
    (direction, shift) for direction in (1, -1) for shift in range(4))


class TrackEvalError(ValueError):
    """Raised when a label or prediction cannot be scored."""


@dataclasses.dataclass(frozen=True)
class PoseLabel:
    """A reference tray pose and its four corners in undistorted pixels.

    ``corners_px`` follows ``rectangle_corners``: BL, BR, FR, FL in the
    rectangle frame. ``visible`` marks the corners that the image actually
    shows; the trainer writes those flags into the YOLO-pose label and the
    scorer ignores hidden corners.
    """

    name: str
    split: str
    center_m: np.ndarray
    yaw_rad: float
    corners_px: np.ndarray
    length_m: float
    width_m: float
    height_m: float
    source: str
    visible: tuple[bool, bool, bool, bool]
    quality: dict
    image: str = ''

    def as_dict(self) -> dict:
        """Return a JSON-ready representation."""
        return {
            'name': self.name,
            'split': self.split,
            'image': self.image,
            'center_m': [float(value) for value in self.center_m],
            'yaw_rad': float(self.yaw_rad),
            'corners_px': [[float(value) for value in corner]
                           for corner in self.corners_px],
            'length_m': float(self.length_m),
            'width_m': float(self.width_m),
            'height_m': float(self.height_m),
            'source': self.source,
            'visible': [bool(flag) for flag in self.visible],
            'quality': dict(self.quality),
        }

    @classmethod
    def from_dict(cls, payload: dict) -> 'PoseLabel':
        """Rebuild a label from :meth:`as_dict` output."""
        corners = np.asarray(payload['corners_px'], dtype=np.float64)
        if corners.shape != (4, 2):
            raise TrackEvalError('corners_px must have shape (4, 2)')
        centre = np.asarray(payload['center_m'], dtype=np.float64)
        if centre.size != 3:
            raise TrackEvalError('center_m must have 3 values')
        visible = tuple(bool(flag) for flag in payload['visible'])
        if len(visible) != 4:
            raise TrackEvalError('visible must have 4 flags')
        return cls(
            name=str(payload['name']),
            split=str(payload['split']),
            center_m=centre,
            yaw_rad=float(payload['yaw_rad']),
            corners_px=corners,
            length_m=float(payload['length_m']),
            width_m=float(payload['width_m']),
            height_m=float(payload['height_m']),
            source=str(payload['source']),
            visible=visible,
            quality=dict(payload.get('quality') or {}),
            image=str(payload.get('image') or ''),
        )


def undistorted_corners(center_m, yaw_rad, length_m, width_m, height_m,
                        camera_matrix, cell_from_camera):
    """Project a tray pose to its four corner pixels (undistorted frame).

    Returns a ``(4, 2)`` array in BL, BR, FR, FL order.
    """
    homography = projection_homography(
        np.asarray(camera_matrix, dtype=np.float64),
        np.asarray(cell_from_camera, dtype=np.float64), float(height_m))
    plane_corners = rectangle_corners(
        np.asarray(center_m, dtype=np.float64).reshape(-1), float(yaw_rad),
        float(length_m), float(width_m))
    return project_plane_points(plane_corners, homography)


def wrap_pi(angle_rad):
    """Wrap an angle to ``[-pi, pi)``."""
    return (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi


def yaw_error_rad(first, second):
    """Return the absolute yaw difference modulo pi (rectangle symmetry)."""
    difference = float(first) - float(second)
    return abs((difference + math.pi / 2.0) % math.pi - math.pi / 2.0)


def pose_error(center_a, yaw_a, center_b, yaw_b):
    """Return ``(planar_mm, yaw_deg)`` between two cell-frame tray poses."""
    first = np.asarray(center_a, dtype=np.float64).reshape(-1)
    second = np.asarray(center_b, dtype=np.float64).reshape(-1)
    if first.size < 2 or second.size < 2:
        raise TrackEvalError('centres need at least 2 values')
    planar_mm = float(np.linalg.norm(first[:2] - second[:2]) * 1e3)
    return planar_mm, math.degrees(yaw_error_rad(yaw_a, yaw_b))


def _assignment_errors(observed, reference):
    """Return per-corner distances under every rectangle symmetry."""
    observed = np.asarray(observed, dtype=np.float64)
    reference = np.asarray(reference, dtype=np.float64)
    if observed.shape != (4, 2) or reference.shape != (4, 2):
        raise TrackEvalError('corner arrays must have shape (4, 2)')
    errors = []
    for direction, shift in _SYMMETRIES:
        indices = [(direction * (index + shift)) % 4 for index in range(4)]
        errors.append(np.linalg.norm(
            observed - reference[indices], axis=1))
    return np.stack(errors, axis=0)


def corner_error_px(observed, reference, visible=None):
    """Score corner pixels under the best rectangle symmetry.

    ``visible`` is an optional 0/1 sequence of four flags; hidden corners are
    dropped before the mean is taken. Returns ``(per_corner_px, mean_px,
    assignment)`` where ``assignment`` is ``(direction, shift)``.
    """
    errors = _assignment_errors(observed, reference)
    keep = np.ones(4, dtype=bool)
    if visible is not None:
        keep = np.asarray(visible, dtype=bool)
        if keep.shape != (4,):
            raise TrackEvalError('visible must have 4 flags')
        if not np.any(keep):
            raise TrackEvalError('no visible corner to score')
    means = errors[:, keep].mean(axis=1)
    best = int(np.argmin(means))
    direction, shift = _SYMMETRIES[best]
    return errors[best], float(means[best]), (direction, shift)


def summarize(values):
    """Return count/mean/median/p95/max for a sequence of floats."""
    array = np.asarray([value for value in values if value is not None],
                       dtype=np.float64)
    if array.size == 0:
        return {'n': 0, 'mean': None, 'median': None, 'p95': None,
                'max': None}
    return {
        'n': int(array.size),
        'mean': float(np.mean(array)),
        'median': float(np.median(array)),
        'p95': float(np.percentile(array, 95)),
        'max': float(np.max(array)),
    }


def score_prediction(label, corners_px, center_m=None, yaw_rad=None):
    """Score one source prediction against a reference label.

    ``corners_px`` must be in the undistorted frame. Returns a dict with the
    visible-corner residual, the pose residual (when a pose was predicted) and
    the best symmetry assignment.
    """
    per_corner, mean_px, assignment = corner_error_px(
        corners_px, label.corners_px, visible=label.visible)
    visible = np.asarray(label.visible, dtype=bool)
    result = {
        'corner_mean_px': mean_px,
        'corner_median_px': float(np.median(per_corner[visible])),
        'corner_max_px': float(np.max(per_corner[visible])),
        'corner_per_corner_px': [float(value) for value in per_corner],
        'assignment': list(assignment),
        'n_visible': int(np.count_nonzero(visible)),
    }
    if center_m is not None and yaw_rad is not None:
        planar_mm, yaw_deg = pose_error(
            center_m, yaw_rad, label.center_m, label.yaw_rad)
        result['center_mm'] = planar_mm
        result['yaw_deg'] = yaw_deg
    return result


def aggregate_scores(scores):
    """Aggregate per-frame :func:`score_prediction` dicts into a summary."""
    if not scores:
        return {'frames': 0}
    result = {'frames': len(scores)}
    for key in ('corner_mean_px', 'corner_median_px', 'corner_max_px',
                'center_mm', 'yaw_deg'):
        values = [score.get(key) for score in scores]
        if any(value is not None for value in values):
            result[key] = summarize(values)
    return result


def best_symmetry_corners(observed, reference):
    """Return ``observed`` re-ordered to ``reference`` under the best symmetry."""
    errors = _assignment_errors(observed, reference)
    direction, shift = _SYMMETRIES[int(np.argmin(errors.mean(axis=1)))]
    indices = [(direction * (index + shift)) % 4 for index in range(4)]
    return np.asarray(observed, dtype=np.float64)[indices]


def crop_side_for(box_width_px, box_height_px, scale=2.5, min_side_px=96,
                  max_side_px=320):
    """Return the square ROI side for a tray box of the given pixel size.

    A fixed multiple of the larger box side keeps the tray at roughly the same
    fraction of the crop across the close-up sweep and the wide session
    frames. The side is clamped so a tiny box is not blown up without limit.
    """
    side = float(scale) * max(float(box_width_px), float(box_height_px))
    return float(min(max(side, float(min_side_px)), float(max_side_px)))


def crop_window(center_px, side_px, image_shape):
    """Return an integer ``(x0, y0, side)`` square window inside the image.

    The window is shifted (not shrunk) to stay inside the frame. Training and
    inference must use this exact function so the crop coordinates agree.
    """
    height, width = image_shape[:2]
    side = int(round(min(float(side_px), float(width), float(height))))
    if side < 1:
        raise TrackEvalError('crop side must be positive')
    x0 = int(round(float(center_px[0]) - side / 2.0))
    y0 = int(round(float(center_px[1]) - side / 2.0))
    x0 = min(max(x0, 0), int(width) - side)
    y0 = min(max(y0, 0), int(height) - side)
    return x0, y0, side


def map_to_crop(corners_px, window):
    """Map full-image pixels to crop pixels (``(x - x0, y - y0)``)."""
    x0, y0, _ = window
    return np.asarray(corners_px, dtype=np.float64) - np.array(
        [float(x0), float(y0)])


def map_from_crop(crop_pixels, window):
    """Map crop pixels back to full-image pixels."""
    x0, y0, _ = window
    return np.asarray(crop_pixels, dtype=np.float64) + np.array(
        [float(x0), float(y0)])
