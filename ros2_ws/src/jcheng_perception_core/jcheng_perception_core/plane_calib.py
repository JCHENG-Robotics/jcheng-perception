"""
2-D plane corrections for a fixed camera view (ROS-free).

A fixed view measures a point on the work plane with a small systematic
error: the extrinsic fit is right on the board but the emitted cell position
is off at the working points. :mod:`cell_frame` models the constant part of
that error as a ``view_bias`` (a translation). This module fits the measured
error from several known points so a translation, a rotated/scaled
(similarity) map or a full affine map can be compared against the residual
noise instead of being guessed from one point.

Convention: ``raw`` points are what the detector emits without any bias
(``--no-view-bias``); ``truth`` points are the independently measured cell
positions. Every fit maps ``raw -> truth`` in the plane and is scored in
millimetres. Leave-one-out is reported next to the in-sample residual so a
richer model cannot hide one bad truth point.
"""

import dataclasses
from typing import Dict, Optional

import numpy as np

MODELS = ('identity', 'translation', 'similarity', 'affine')
# A similarity needs two non-coincident points; an affine has 6 parameters,
# so 5 points leave at least 4 residual degrees of freedom.
_MIN_SAMPLES = {'identity': 1, 'translation': 1, 'similarity': 3, 'affine': 5}


class PlaneCalibError(ValueError):
    """Raised when the point sets cannot be fitted."""


@dataclasses.dataclass(frozen=True)
class PlaneFit:
    """One fitted plane correction and its residuals."""

    model: str
    scale: float
    rotation_deg: float
    offset_m: np.ndarray
    affine: Optional[np.ndarray]
    samples: int
    rms_mm: float
    max_mm: float
    loo_max_mm: Optional[float]

    def apply(self, points):
        """Map raw plane points through the fitted correction."""
        points = _as_points(points)
        if self.affine is not None:
            homogeneous = np.column_stack([points, np.ones(len(points))])
            return homogeneous @ self.affine.T
        rotation = _rotation(self.rotation_deg)
        return self.scale * points @ rotation.T + self.offset_m

    def to_dict(self):
        """Return a JSON-serialisable summary."""
        payload = {
            'model': self.model,
            'samples': self.samples,
            'scale': self.scale,
            'rotation_deg': self.rotation_deg,
            'offset_m': self.offset_m.tolist(),
            'rms_mm': self.rms_mm,
            'max_mm': self.max_mm,
            'loo_max_mm': self.loo_max_mm,
        }
        if self.affine is not None:
            payload['affine'] = self.affine.tolist()
        return payload


@dataclasses.dataclass(frozen=True)
class PlaneCalibration:
    """All fits for one point set plus the models that could not be fitted."""

    fits: Dict[str, PlaneFit]
    errors: Dict[str, str]

    def best(self):
        """Return the models sorted by worst residual."""
        return sorted(self.fits.values(), key=lambda fit: fit.max_mm)


def _as_points(points):
    """Return an ``(n, 2)`` float array or raise."""
    try:
        array = np.asarray(points, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise PlaneCalibError('points must be numeric') from error
    if array.ndim != 2 or array.shape[1] != 2:
        raise PlaneCalibError(
            'points must be an (n, 2) array, got {}'.format(array.shape))
    if len(array) == 0:
        raise PlaneCalibError('points must not be empty')
    if not np.all(np.isfinite(array)):
        raise PlaneCalibError('points must be finite')
    return array


def _rotation(angle_deg):
    """Return the 2x2 rotation for an angle in degrees."""
    angle = np.radians(float(angle_deg))
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def _residuals(predicted, truth):
    """Return ``(rms_mm, max_mm)`` of the plane residuals."""
    error = np.linalg.norm(predicted - truth, axis=1) * 1e3
    return float(np.sqrt(np.mean(error ** 2))), float(error.max())


def _fit_model(model, raw, truth):
    """Fit one model; return ``(scale, rotation_deg, offset, affine)``."""
    if model == 'identity':
        return 1.0, 0.0, np.zeros(2), None
    if model == 'translation':
        return 1.0, 0.0, truth.mean(axis=0) - raw.mean(axis=0), None
    if model == 'similarity':
        mu_raw = raw.mean(axis=0)
        mu_truth = truth.mean(axis=0)
        x = raw - mu_raw
        y = truth - mu_truth
        variance = float((x ** 2).sum() / len(raw))
        if variance <= 1e-12:
            raise PlaneCalibError(
                'the raw points are coincident; a scale cannot be fitted')
        u, singular, vt = np.linalg.svd(y.T @ x / len(raw))
        flip = np.eye(2)
        if np.linalg.det(u) * np.linalg.det(vt) < 0.0:
            flip[-1, -1] = -1.0
        rotation = u @ flip @ vt
        scale = float(np.trace(np.diag(singular) @ flip) / variance)
        offset = mu_truth - scale * rotation @ mu_raw
        angle = float(np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0])))
        return scale, angle, offset, None
    if model == 'affine':
        homogeneous = np.column_stack([raw, np.ones(len(raw))])
        solution, _, rank, _ = np.linalg.lstsq(homogeneous, truth, rcond=None)
        if rank < 3:
            raise PlaneCalibError(
                'the raw points are degenerate; an affine map cannot be fitted')
        return 1.0, 0.0, np.zeros(2), np.asarray(solution.T)
    raise PlaneCalibError(
        'unknown model {!r}; expected one of {}'.format(
            model, ', '.join(MODELS)))


def _fit_one(model, raw, truth, *, with_loo=True):
    """Fit and score one model."""
    samples = len(raw)
    if samples < _MIN_SAMPLES[model]:
        raise PlaneCalibError(
            'model {!r} needs at least {} samples, got {}'.format(
                model, _MIN_SAMPLES[model], samples))
    scale, angle, offset, affine = _fit_model(model, raw, truth)
    fit = PlaneFit(
        model=model,
        scale=scale,
        rotation_deg=angle,
        offset_m=offset,
        affine=affine,
        samples=samples,
        rms_mm=0.0,
        max_mm=0.0,
        loo_max_mm=None,
    )
    rms_mm, max_mm = _residuals(fit.apply(raw), truth)
    loo_max = None
    if with_loo and samples > _MIN_SAMPLES[model]:
        worst = 0.0
        for index in range(samples):
            keep = [other for other in range(samples) if other != index]
            inner = _fit_one(model, raw[keep], truth[keep], with_loo=False)
            error = np.linalg.norm(
                inner.apply(raw[index:index + 1])[0] - truth[index]) * 1e3
            worst = max(worst, float(error))
        loo_max = worst
    return dataclasses.replace(
        fit, rms_mm=rms_mm, max_mm=max_mm, loo_max_mm=loo_max)


def fit_plane_correction(raw, truth, models=MODELS):
    """Fit every requested model and return a :class:`PlaneCalibration`.

    Models the sample count cannot support are recorded in ``errors`` rather
    than aborting the comparison, so a 2-point run still reports what it can.
    """
    raw = _as_points(raw)
    truth = _as_points(truth)
    if raw.shape != truth.shape:
        raise PlaneCalibError(
            'raw and truth must have the same shape: {} vs {}'.format(
                raw.shape, truth.shape))
    fits = {}
    errors = {}
    requested = list(models)
    if 'identity' not in requested:
        requested.append('identity')
    for model in requested:
        try:
            fits[model] = _fit_one(model, raw, truth)
        except PlaneCalibError as error:
            errors[model] = str(error)
    return PlaneCalibration(fits=fits, errors=errors)


@dataclasses.dataclass(frozen=True)
class Holdout:
    """Independent points scored against one fitted model."""

    model: str
    samples: int
    rms_mm: float
    max_mm: float
    errors_mm: tuple

    def to_dict(self):
        """Return a JSON-serialisable summary."""
        return {
            'model': self.model,
            'samples': self.samples,
            'rms_mm': self.rms_mm,
            'max_mm': self.max_mm,
            'errors_mm': list(self.errors_mm),
        }


def evaluate_holdout(fit, raw, truth):
    """Score a fit on points it never saw."""
    raw = _as_points(raw)
    truth = _as_points(truth)
    if raw.shape != truth.shape:
        raise PlaneCalibError(
            'raw and truth must have the same shape: {} vs {}'.format(
                raw.shape, truth.shape))
    predicted = fit.apply(raw)
    errors = np.linalg.norm(predicted - truth, axis=1) * 1e3
    return Holdout(
        model=fit.model,
        samples=len(errors),
        rms_mm=float(np.sqrt(np.mean(errors ** 2))),
        max_mm=float(errors.max()),
        errors_mm=tuple(float(value) for value in errors),
    )


def recommend(fits, *, translation_max_mm=3.0, truth_sigma_mm=0.0,
              scale_tolerance=0.02, rotation_tolerance_deg=0.5,
              loo_max_mm=5.0, holdout=None, min_similarity_samples=5):
    """Return ``(model, reasons)`` for the simplest adequate model.

    ``truth_sigma_mm`` is the per-point uncertainty of the truth measurements.
    A hand-guided touch is worth a few millimetres, so a 3 mm gate would call
    every honest fit inadequate. The gate is therefore
    ``max(translation_max_mm, 2 * truth_sigma_mm)``, and a richer model is
    only preferred when it improves the worst residual by at least one
    ``truth_sigma_mm`` (otherwise the improvement is inside the measurement
    noise). A common offset in every truth cancels: only the *spread* of the
    truth errors matters, which is what the model comparison looks at.
    """
    gate_mm = max(float(translation_max_mm), 2.0 * float(truth_sigma_mm))
    loo_gate_mm = max(float(loo_max_mm), 3.0 * float(truth_sigma_mm))
    holdout_ok = True
    if holdout is not None:
        holdout_ok = holdout.max_mm <= gate_mm
    reasons = []
    translation = fits.get('translation')
    similarity = fits.get('similarity')
    if translation is None:
        reasons.append('no translation fit')
    if truth_sigma_mm > 0.0:
        reasons.append(
            'truth sigma {:.1f} mm -> residual gate {:.1f} mm'.format(
                truth_sigma_mm, gate_mm))
    if translation is not None and translation.max_mm <= gate_mm:
        scale_ok = similarity is None or \
            abs(similarity.scale - 1.0) <= scale_tolerance
        rotation_ok = similarity is None or \
            abs(similarity.rotation_deg) <= rotation_tolerance_deg
        if scale_ok and rotation_ok and holdout_ok:
            return 'translation', reasons + [
                'worst translation residual {:.2f} mm <= {:.2f} mm'.format(
                    translation.max_mm, gate_mm),
                'similarity scale {:.4f}, rotation {:.2f} deg are small'.format(
                    similarity.scale if similarity else 1.0,
                    similarity.rotation_deg if similarity else 0.0),
            ]
        reasons.append(
            'translation residual is small but the similarity fit needs '
            'scale {:.4f} / rotation {:.2f} deg'.format(
                similarity.scale, similarity.rotation_deg))
    elif translation is not None:
        reasons.append(
            'worst translation residual {:.2f} mm > {:.2f} mm'.format(
                translation.max_mm, gate_mm))
    if holdout is not None and not holdout_ok:
        reasons.append(
            'holdout worst {:.2f} mm > {:.2f} mm'.format(
                holdout.max_mm, gate_mm))
    if similarity is not None and similarity.max_mm <= gate_mm and (
            similarity.loo_max_mm is None or
            similarity.loo_max_mm <= loo_gate_mm) and (
                translation is None or
                translation.max_mm - similarity.max_mm >= truth_sigma_mm) and (
                similarity.samples >= min_similarity_samples) and holdout_ok:
        return 'similarity', reasons + [
            'similarity worst {:.2f} mm, leave-one-out {:.2f} mm'.format(
                similarity.max_mm,
                similarity.loo_max_mm
                if similarity.loo_max_mm is not None else float('nan')),
            'similarity scale {:.4f}, rotation {:.2f} deg'.format(
                similarity.scale, similarity.rotation_deg)]
    if similarity is not None:
        reasons.append(
            'similarity worst {:.2f} mm, leave-one-out {:.2f} mm'.format(
                similarity.max_mm,
                similarity.loo_max_mm
                if similarity.loo_max_mm is not None else float('nan')))
    return 'inconclusive', reasons + [
        'no model explains the points inside the gate; check the truth '
        'points and the seeds']


def tray_center_from_edge_touches(
    far_edge_m, right_edge_m, yaw_deg, *, length_m=0.128, width_m=0.086,
    reference_m=None, max_offset_m=0.06,
):
    """Return the tray top-face centre from two edge touches.

    A touch gives one point on an edge line, so it constrains only the
    coordinate perpendicular to that edge. Touching the two perpendicular
    edges the detector uses (the ``-u`` far edge and the ``+v`` right edge,
    see :mod:`known_rectangle`) gives both coordinates::

        c . u = A . u + length/2      (A on the far edge)
        c . v = B . v - width/2       (B on the right edge)

    ``reference_m`` is the camera's rough centre; when given, a result more
    than ``max_offset_m`` away is rejected instead of returned, which catches
    a mis-identified edge (the wrong side touched) rather than writing a
    plausible-looking wrong truth.
    """
    yaw = np.radians(float(yaw_deg))
    u = np.array([np.cos(yaw), np.sin(yaw)])
    v = np.array([-np.sin(yaw), np.cos(yaw)])
    first = _as_points([far_edge_m])[0]
    second = _as_points([right_edge_m])[0]
    along_u = float(first @ u) + float(length_m) / 2.0
    along_v = float(second @ v) - float(width_m) / 2.0
    centre = along_u * u + along_v * v
    if reference_m is not None:
        reference = _as_points([reference_m])[0]
        offset = float(np.linalg.norm(centre - reference))
        if offset > float(max_offset_m):
            raise PlaneCalibError(
                'the touch pair gives {:.1f} mm to the camera centre '
                '({:.2f} mm allowed); check which edges were touched'.format(
                    offset * 1e3, max_offset_m * 1e3))
    return centre
