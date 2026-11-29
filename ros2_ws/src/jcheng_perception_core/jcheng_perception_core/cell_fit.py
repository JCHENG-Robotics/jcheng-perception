"""
Least-squares rigid fit for cell-frame touch points (no ROS dependency).

Touch-point calibration measures the same physical points twice: in the cell
frame (from the workcell datum or a fixed board) and in ``base_link`` (from
bus-measured joints plus forward kinematics). This module fits the rigid
``T_cell_base`` that maps ``base_link`` coordinates into the cell frame and
scores a held-out set. It does not touch a device, a CAN channel or a DDS
graph; the operator supplies the points and the evidence.

The fit is translation-dominant by nature: touch points carry no orientation,
so ``rotation_rms_deg`` is an angular proxy derived from the point residuals
and the point-cloud radius, not a measured orientation residual.
"""

import dataclasses
import json
import math
from typing import List, Optional, Tuple

import numpy as np


class CellFitError(ValueError):
    """Raised when touch points cannot produce a trustworthy fit."""


@dataclasses.dataclass(frozen=True)
class TouchPoint:
    """One physical point measured in ``cell`` and ``base_link``."""

    cell: np.ndarray
    base: np.ndarray
    label: str = ''


@dataclasses.dataclass(frozen=True)
class FitResult:
    """Rigid fit and its residuals."""

    matrix: np.ndarray
    translation_rms_mm: float
    translation_max_mm: float
    rotation_rms_deg: float
    samples: int
    mean_radius_mm: float
    holdout_samples: int
    holdout_rms_mm: Optional[float]
    holdout_max_mm: Optional[float]

    def as_dict(self):
        """Return a JSON-serialisable result."""
        holdout = None
        if self.holdout_samples:
            holdout = {
                'samples': self.holdout_samples,
                'rms_mm': self.holdout_rms_mm,
                'max_mm': self.holdout_max_mm,
            }
        return {
            'matrix': self.matrix.tolist(),
            'translation_rms_mm': self.translation_rms_mm,
            'translation_max_mm': self.translation_max_mm,
            'rotation_rms_deg': self.rotation_rms_deg,
            'samples': self.samples,
            'mean_radius_mm': self.mean_radius_mm,
            'holdout': holdout,
        }


def _vector(value, name):
    """Return a finite 3-vector or raise."""
    try:
        vector = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise CellFitError('{} must be numeric'.format(name)) from error
    if vector.shape != (3,):
        raise CellFitError(
            '{} must have shape (3,), got {}'.format(name, vector.shape))
    if not np.all(np.isfinite(vector)):
        raise CellFitError('{} must be finite'.format(name))
    return vector


def _finite_float(value, name):
    """Return a finite float or raise."""
    if isinstance(value, bool):
        raise CellFitError('{} must be a number'.format(name))
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise CellFitError('{} must be a number'.format(name)) from error
    if not math.isfinite(number):
        raise CellFitError('{} must be finite'.format(name))
    return number


def _stack(points, name):
    """Validate a point list and return ``(cell, base)`` arrays."""
    points = list(points)
    if not points:
        raise CellFitError('{} must not be empty'.format(name))
    for index, point in enumerate(points):
        if not isinstance(point, TouchPoint):
            raise CellFitError(
                '{}[{}] must be a TouchPoint'.format(name, index))
    cell = np.asarray([_vector(point.cell, '{}[{}].cell'.format(
        name, index)) for index, point in enumerate(points)])
    base = np.asarray([_vector(point.base, '{}[{}].base'.format(
        name, index)) for index, point in enumerate(points)])
    return cell, base


def fit_cell_transform(points, holdout=()):
    """Fit ``T_cell_base`` from touch points and score a hold-out set."""
    points = list(points)
    holdout = list(holdout)
    if len(points) < 3:
        raise CellFitError(
            'at least 3 touch points are required, got {}'.format(
                len(points)))
    cell, base = _stack(points, 'points')
    base_centered = base - base.mean(axis=0)
    rank = int(np.linalg.matrix_rank(base_centered))
    if rank < 2:
        raise CellFitError(
            'touch points are collinear in base_link; use points that span '
            'at least a plane')
    cell_centered = cell - cell.mean(axis=0)
    covariance = base_centered.T @ cell_centered
    left, _, right = np.linalg.svd(covariance)
    correction = np.eye(3)
    correction[2, 2] = 1.0 if np.linalg.det(
        right.T @ left.T) >= 0.0 else -1.0
    rotation = right.T @ correction @ left.T
    translation = cell.mean(axis=0) - rotation @ base.mean(axis=0)
    matrix = np.eye(4, dtype=np.float64)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    residuals = cell - (base @ rotation.T + translation)
    errors_mm = np.linalg.norm(residuals, axis=1) * 1000.0
    rms_mm = float(np.sqrt(np.mean(errors_mm ** 2)))
    max_mm = float(np.max(errors_mm))
    mean_radius_mm = float(np.mean(np.linalg.norm(base_centered, axis=1))) \
        * 1000.0
    if mean_radius_mm > 0.0:
        rotation_rms_deg = math.degrees(
            math.atan2(rms_mm, mean_radius_mm))
    else:
        rotation_rms_deg = 0.0
    holdout_samples = 0
    holdout_rms = None
    holdout_max = None
    if holdout:
        holdout_cell, holdout_base = _stack(holdout, 'holdout')
        predicted = holdout_base @ rotation.T + translation
        holdout_errors = np.linalg.norm(
            holdout_cell - predicted, axis=1) * 1000.0
        holdout_samples = int(holdout_errors.size)
        holdout_rms = float(np.sqrt(np.mean(holdout_errors ** 2)))
        holdout_max = float(np.max(holdout_errors))
    return FitResult(
        matrix=matrix,
        translation_rms_mm=rms_mm,
        translation_max_mm=max_mm,
        rotation_rms_deg=rotation_rms_deg,
        samples=len(points),
        mean_radius_mm=mean_radius_mm,
        holdout_samples=holdout_samples,
        holdout_rms_mm=holdout_rms,
        holdout_max_mm=holdout_max,
    )


def _parse_point(entry, name):
    """Parse one JSON point entry."""
    if not isinstance(entry, dict):
        raise CellFitError('{} must be a mapping'.format(name))
    label = entry.get('label', '')
    if label is None:
        label = ''
    if not isinstance(label, str):
        raise CellFitError('{}.label must be a string'.format(name))
    return TouchPoint(
        cell=_vector(entry.get('cell'), '{}.cell'.format(name)),
        base=_vector(entry.get('base'), '{}.base'.format(name)),
        label=label.strip(),
    )


def load_touch_points(path) -> Tuple[List[TouchPoint], List[TouchPoint]]:
    """Load a touch-point JSON file and return ``(points, holdout)``."""
    with open(path, 'r', encoding='utf-8') as handle:
        document = json.load(handle)
    if not isinstance(document, dict):
        raise CellFitError('touch-point document must be a mapping')
    unit = document.get('unit')
    if unit != 'm':
        raise CellFitError(
            'unit must be "m"; convert millimetres before recording')
    raw_points = document.get('points')
    if not isinstance(raw_points, list) or not raw_points:
        raise CellFitError('points must be a non-empty list')
    points = [
        _parse_point(entry, 'points[{}]'.format(index))
        for index, entry in enumerate(raw_points)
    ]
    raw_holdout = document.get('holdout', []) or []
    if not isinstance(raw_holdout, list):
        raise CellFitError('holdout must be a list')
    holdout = [
        _parse_point(entry, 'holdout[{}]'.format(index))
        for index, entry in enumerate(raw_holdout)
    ]
    return points, holdout
