#!/usr/bin/env python3
"""Fit a top-camera plane correction from several known points.

This closes the question the single-point ``view_bias`` cannot answer: is the
error a constant offset (translate the emitted target) or does it grow with
position (a scale/rotation that needs a richer correction)?

Each sample is one tray (or board) pose with two inputs:

* ``seed_m`` / ``seed_yaw_deg`` - a rough pose for the edge fit, in the raw
  detector frame (what ``--no-view-bias`` would print);
* ``truth_m`` - the same pose measured independently (a seated slot, a touch
  point, a wrist two-view fit or a ruler), with ``truth_source`` recorded.

The tool runs the **raw** detection (no ``view_bias``), fits identity,
translation, similarity and affine maps, reports in-sample and leave-one-out
residuals, and prints a recommendation. It never edits the config; the
numbers it prints are pasted by hand after review, which keeps the
calibration history explicit.

Manifest::

    schema: jcheng.perception.top_calib_samples.v1
    frame: camera_color_optical_frame
    samples:
      - id: p1
        image: evidence/.../top_p1.png
        seed_m: [0.2094, 0.1288]
        seed_yaw_deg: 1.5
        truth_m: [0.19908, 0.00044]
        truth_yaw_deg: 0.97
        truth_source: seated_slot
        note: tray seated in the known slot

Offline (no device)::

    python3 scripts/top_calib_multipoint.py --samples samples.yaml --json
    python3 scripts/top_calib_multipoint.py --samples samples.yaml \
      --grid-mm 16 --out evidence/.../report.json
"""

import argparse
import datetime
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

import yaml  # noqa: E402

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
    view_bias_for,
)
from jcheng_perception_core.known_rectangle import scan_seeds  # noqa: E402

from jcheng_perception_core.plane_calib import (  # noqa: E402
    PlaneCalibError,
    evaluate_holdout,
    fit_height_and_lateral,
    fit_plane_correction,
    ray_slopes,
    recommend,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_INTRINSICS = os.path.join(
    ROOT, 'evidence', 'calibration_20261130_cell_frame',
    'top_intrinsics_result.json')
DEFAULT_FRAME = 'camera_color_optical_frame'
DEFAULT_LENGTH_M = 0.128
DEFAULT_WIDTH_M = 0.086
DEFAULT_HEIGHT_M = 0.017
SCHEMA = 'jcheng.perception.top_calib_samples.v1'
TRUTH_SOURCES = ('seated_slot', 'touch_point', 'wrist_view', 'ruler', 'other')
ROLES = ('fit', 'validation')


class ManifestError(ValueError):
    """Raised when the sample manifest or one of its files is unusable."""


def _resolve(path, manifest_path):
    """Return an existing path for a repo-relative or manifest-relative entry."""
    candidates = [path]
    if not os.path.isabs(path):
        candidates.append(os.path.join(ROOT, path))
        candidates.append(os.path.join(
            os.path.dirname(os.path.abspath(manifest_path)), path))
    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    raise ManifestError('cannot find sample file {!r}'.format(path))


def _vec2(value, name):
    """Return a finite 2-vector or exit."""
    try:
        numbers = [float(item) for item in value]
    except (TypeError, ValueError):
        raise ManifestError('{} must be two numbers'.format(name))
    if len(numbers) != 2 or not all(math.isfinite(v) for v in numbers):
        raise ManifestError('{} must be two finite numbers'.format(name))
    return numbers


def load_manifest(path):
    """Load and validate the sample manifest."""
    with open(path, encoding='utf-8') as handle:
        document = yaml.safe_load(handle)
    if not isinstance(document, dict):
        raise ManifestError('manifest must be a mapping')
    if document.get('schema') != SCHEMA:
        raise ManifestError('schema must be {!r}'.format(SCHEMA))
    samples = document.get('samples')
    if not isinstance(samples, list) or not samples:
        raise ManifestError('manifest.samples must be a non-empty list')
    parsed = []
    for index, entry in enumerate(samples):
        if not isinstance(entry, dict):
            raise ManifestError('samples[{}] must be a mapping'.format(index))
        sample_id = str(entry.get('id') or 's{}'.format(index + 1))
        image = entry.get('image')
        if not isinstance(image, str) or not image:
            raise ManifestError('{}: image is required'.format(sample_id))
        source = entry.get('truth_source')
        if source not in TRUTH_SOURCES:
            raise ManifestError(
                '{}: truth_source must be one of {}'.format(
                    sample_id, ', '.join(TRUTH_SOURCES)))
        role = entry.get('role', 'fit')
        if role not in ROLES:
            raise ManifestError(
                '{}: role must be one of {}'.format(
                    sample_id, ', '.join(ROLES)))
        parsed.append({
            'id': sample_id,
            'image': image,
            'seed_m': _vec2(entry.get('seed_m'), '{}: seed_m'.format(sample_id)),
            'seed_yaw_deg': float(entry.get('seed_yaw_deg', 0.0)),
            'truth_m': _vec2(entry.get('truth_m'), '{}: truth_m'.format(
                sample_id)),
            'truth_yaw_deg': (
                None if entry.get('truth_yaw_deg') is None
                else float(entry.get('truth_yaw_deg'))),
            'truth_source': source,
            'role': role,
            'tray_height_m': (None if entry.get('tray_height_m') is None
                              else float(entry.get('tray_height_m'))),
            'top_height_m': (None if entry.get('top_height_m') is None
                             else float(entry.get('top_height_m'))),
            'truth_sigma_mm': (
                None if entry.get('truth_sigma_mm') is None
                else float(entry.get('truth_sigma_mm'))),
            'note': str(entry.get('note') or ''),
        })
    return str(document.get('frame') or DEFAULT_FRAME), parsed


def _load_intrinsics(path):
    """Return ``(camera_matrix, distortion, resolution)``."""
    with open(path, encoding='utf-8') as handle:
        payload = json.load(handle)
    matrix = np.asarray(payload['K'], dtype=np.float64)
    distortion = np.asarray(payload['D'], dtype=np.float64).reshape(1, -1)
    resolution = tuple(int(value) for value in payload['resolution'])
    return matrix, distortion, resolution


def _detect(gray, camera_matrix, transform, sample, args):
    """Run the raw (unbiased) edge fit for one sample.

    With ``--grid-mm`` a dense grid of seeds around ``seed_m`` is scanned and
    the best edge fit wins; this is the same robustness trick the operator
    workflow uses on the translucent grid tray.
    """
    return scan_seeds(
        gray, camera_matrix, transform,
        sample['seed_m'], math.radians(sample['seed_yaw_deg']),
        args.length, args.width, args.height,
        radius_m=max(0.0, args.grid_mm) / 1000.0,
        step_m=max(0.5, args.grid_step_mm) / 1000.0,
        yaw_offsets_deg=[float(value)
                         for value in args.yaw_grid_deg.split(',')],
        max_rms_m=args.max_rms_mm / 1000.0,
        search_px=args.search_px, samples=args.fit_samples,
    )


def _registered_error(raw_xy, truth_xy, bias):
    """Return the residual of the currently registered view bias."""
    if bias is None:
        return None
    predicted = raw_xy + bias.offset_m[:2]
    return float(np.linalg.norm(predicted - truth_xy) * 1e3)


def main(argv=None):
    """Run the tool and return an exit code."""
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--samples', required=True)
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=DEFAULT_INTRINSICS)
    parser.add_argument('--frame', default=None,
                        help='camera frame (default: the manifest frame)')
    parser.add_argument('--length', type=float, default=DEFAULT_LENGTH_M)
    parser.add_argument('--width', type=float, default=DEFAULT_WIDTH_M)
    parser.add_argument('--height', type=float, default=DEFAULT_HEIGHT_M)
    parser.add_argument('--grid-mm', type=float, default=0.0,
                        help='dense seed scan radius (0 = single seed)')
    parser.add_argument('--grid-step-mm', type=float, default=3.0)
    parser.add_argument('--yaw-grid-deg', default='-2,0,2')
    parser.add_argument('--search-px', type=int, default=16)
    parser.add_argument('--fit-samples', type=int, default=64)
    parser.add_argument('--max-rms-mm', type=float, default=2.5)
    parser.add_argument('--top-height-m', type=float, default=0.017,
                        help='plane height the samples were detected at, when '
                             'a sample does not record its own')
    parser.add_argument(
        '--truth-sigma-mm', type=float, default=3.0,
        help='per-point truth uncertainty; the residual gate is '
             'max(3 mm, 2 sigma). A seated slot is ~1 mm, a hand-guided '
             'touch a few mm')
    parser.add_argument('--out', default=None)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(argv)
    if args.grid_mm < 0 or args.grid_step_mm <= 0:
        parser.error('--grid-mm must be non-negative and --grid-step-mm positive')
    if args.max_rms_mm <= 0:
        parser.error('--max-rms-mm must be positive')

    import cv2

    try:
        manifest_frame, samples = load_manifest(args.samples)
    except ManifestError as error:
        print(error, file=sys.stderr)
        return 2
    except OSError as error:
        print('cannot read {}: {}'.format(args.samples, error), file=sys.stderr)
        return 2
    frame = args.frame or manifest_frame
    camera_matrix, distortion, resolution = _load_intrinsics(args.intrinsics)
    registry = load_cell_frame(args.config)
    transform = transform_between(registry, 'cell', frame)
    bias = view_bias_for(registry, frame)

    rows = []
    failures = []
    for sample in samples:
        try:
            path = _resolve(sample['image'], args.samples)
        except ManifestError as error:
            failures.append((sample['id'], str(error)))
            continue
        image = cv2.imread(path)
        if image is None:
            failures.append((sample['id'], 'cannot read {}'.format(path)))
            continue
        if (image.shape[1], image.shape[0]) != resolution:
            failures.append((
                sample['id'], 'image is {}x{}, intrinsics are {}x{}'.format(
                    image.shape[1], image.shape[0], *resolution)))
            continue
        undistorted = cv2.undistort(image, camera_matrix, distortion)
        gray = cv2.cvtColor(undistorted, cv2.COLOR_BGR2GRAY)
        detected = _detect(gray, camera_matrix, transform, sample, args)
        if detected is None:
            failures.append((sample['id'], 'no edge fit inside the gates'))
            continue
        result, edge_rms_mm = detected
        raw_xy = np.array(result.center_m[:2], dtype=np.float64)
        truth_xy = np.array(sample['truth_m'], dtype=np.float64)
        sigma_mm = (sample['truth_sigma_mm']
                    if sample['truth_sigma_mm'] is not None
                    else args.truth_sigma_mm)
        rows.append({
            'id': sample['id'],
            'raw_m': raw_xy.tolist(),
            'truth_m': truth_xy.tolist(),
            'raw_error_mm': float(np.linalg.norm(raw_xy - truth_xy) * 1e3),
            'registered_error_mm': _registered_error(raw_xy, truth_xy, bias),
            'yaw_deg': float(np.degrees(result.yaw_rad)),
            'truth_yaw_deg': sample['truth_yaw_deg'],
            'yaw_error_deg': (
                None if sample['truth_yaw_deg'] is None
                else float(((np.degrees(result.yaw_rad)
                             - sample['truth_yaw_deg'] + 90.0) % 180.0)
                           - 90.0)),
            'edge_rms_mm': edge_rms_mm,
            'truth_source': sample['truth_source'],
            'role': sample['role'],
            'tray_height_m': sample['tray_height_m'],
            'top_height_m': sample['top_height_m'],
            'truth_sigma_mm': sigma_mm,
            'note': sample['note'],
        })

    if failures:
        for sample_id, reason in failures:
            print('{}: {}'.format(sample_id, reason), file=sys.stderr)
        print('{} sample(s) failed; refusing to fit a partial set'.format(
            len(failures)), file=sys.stderr)
        return 2
    if len(rows) < 2:
        print('need at least 2 good samples to compare models', file=sys.stderr)
        return 2

    truth_sigma_mm = max(row['truth_sigma_mm'] for row in rows)
    fit_rows = [row for row in rows if row['role'] == 'fit']
    holdout_rows = [row for row in rows if row['role'] == 'validation']
    if len(fit_rows) < 2:
        print('need at least 2 fit samples, got {}'.format(len(fit_rows)),
              file=sys.stderr)
        return 2
    if len(fit_rows) < 3:
        print('note: fewer than 3 fit samples; no model can be preferred',
              file=sys.stderr)
    camera_position = transform_between(registry, 'cell', frame)[:3, 3]
    height_report = None
    if all(row['tray_height_m'] is not None for row in rows):
        def _rays(selected):
            return np.vstack([
                ray_slopes(camera_position, [row['raw_m']],
                           row['top_height_m'] if row['top_height_m'] is not None
                           else args.top_height_m)[0]
                for row in selected])

        fit_rays = _rays(fit_rows)
        try:
            height_fit = fit_height_and_lateral(
                fit_rays,
                np.array([row['raw_m'] for row in fit_rows]),
                np.array([row['truth_m'] for row in fit_rows]),
                np.array([row['tray_height_m'] for row in fit_rows]),
                [row['top_height_m'] if row['top_height_m'] is not None
                 else args.top_height_m for row in fit_rows],
                truth_sigma_mm=truth_sigma_mm)
        except PlaneCalibError as error:
            print('height fit failed: {}'.format(error), file=sys.stderr)
            return 2
        height_report = height_fit.to_dict()
        # replace every raw point by its height-corrected position
        for row in rows:
            rays = ray_slopes(
                camera_position, [row['raw_m']],
                row['top_height_m'] if row['top_height_m'] is not None
                else args.top_height_m)[0]
            dz = (row['tray_height_m'] + height_fit.delta_m
                  - (row['top_height_m'] if row['top_height_m'] is not None
                     else args.top_height_m))
            row['raw_m'] = [float(row['raw_m'][0] + dz * rays[0]),
                            float(row['raw_m'][1] + dz * rays[1])]

    raw = np.array([row['raw_m'] for row in fit_rows])
    truth = np.array([row['truth_m'] for row in fit_rows])
    try:
        calibration = fit_plane_correction(raw, truth)
    except PlaneCalibError as error:
        print('cannot fit: {}'.format(error), file=sys.stderr)
        return 2
    holdout = None
    if holdout_rows:
        holdout_raw = np.array([row['raw_m'] for row in holdout_rows])
        holdout_truth = np.array([row['truth_m'] for row in holdout_rows])
        translation_fit = calibration.fits.get('translation')
        if translation_fit is not None:
            holdout = evaluate_holdout(
                translation_fit, holdout_raw, holdout_truth)
    model, reasons = recommend(
        calibration.fits, truth_sigma_mm=truth_sigma_mm, holdout=holdout)

    report = {
        'schema': 'jcheng.perception.top_calib_report.v1',
        'generated': datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
        'frame': frame,
        'config': os.path.relpath(os.path.abspath(args.config), ROOT),
        'intrinsics': os.path.relpath(os.path.abspath(args.intrinsics), ROOT),
        'registered_view_bias_m': (
            None if bias is None else bias.offset_m.tolist()),
        'truth_sigma_mm': truth_sigma_mm,
        'samples': rows,
        'fits': {name: fit.to_dict()
                 for name, fit in calibration.fits.items()},
        'fit_errors': calibration.errors,
        'fit_samples': [row['id'] for row in fit_rows],
        'holdout_samples': [row['id'] for row in holdout_rows],
        'holdout': None if holdout is None else holdout.to_dict(),
        'height_fit': height_report,
        'recommendation': {'model': model, 'reasons': reasons},
    }
    translation = calibration.fits.get('translation')
    if model == 'translation' and translation is not None:
        report['suggested_view_bias'] = {
            'offset_m': [round(float(value), 4)
                         for value in translation.offset_m],
            'samples': translation.samples,
            'max_mm': translation.max_mm,
            'loo_max_mm': translation.loo_max_mm,
        }
    similarity = calibration.fits.get('similarity')
    if similarity is not None:
        report['similarity'] = {
            'scale': similarity.scale,
            'rotation_deg': similarity.rotation_deg,
            'offset_m': [round(float(value), 4)
                         for value in similarity.offset_m],
        }

    if args.out:
        with open(args.out, 'w', encoding='utf-8') as handle:
            json.dump(report, handle, indent=2, sort_keys=True)
            handle.write('\n')

    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0

    print('sample          role   raw x,y          truth x,y        raw err  '
          'registered  edge rms  yaw err')
    for row in rows:
        registered = row['registered_error_mm']
        print('{:14s}  {:5s}  {:6.4f},{:6.4f}  {:6.4f},{:6.4f}  {:6.2f}  '
              '{:>10s}  {:7.2f}  {:>7s}'.format(
                  row['id'], row['role'][:5], row['raw_m'][0], row['raw_m'][1],
                  row['truth_m'][0], row['truth_m'][1], row['raw_error_mm'],
                  'n/a' if registered is None else '{:.2f}'.format(registered),
                  row['edge_rms_mm'],
                  'n/a' if row['yaw_error_deg'] is None
                  else '{:.2f}'.format(row['yaw_error_deg'])))
    print()
    print('model        scale     rot deg    offset (mm)      rms    max   '
          'loo')
    for name in ('identity', 'translation', 'similarity', 'affine'):
        fit = calibration.fits.get(name)
        if fit is None:
            print('{:12s} {}'.format(
                name, calibration.errors.get(name, 'not fitted')))
            continue
        print('{:12s} {:8.4f}  {:8.3f}   ({:6.2f},{:6.2f})  {:6.2f}  {:6.2f}  {}'
              .format(
                  name, fit.scale, fit.rotation_deg,
                  fit.offset_m[0] * 1e3, fit.offset_m[1] * 1e3,
                  fit.rms_mm, fit.max_mm,
                  'n/a' if fit.loo_max_mm is None
                  else '{:.2f}'.format(fit.loo_max_mm)))
    print()
    if height_report is not None:
        print('height   delta=%+.4f m  effective=%.4f m  sigma_delta=%s mm  '
              'prediction=%s mm'.format(
                  height_report['delta_m'], height_report['h_effective_m'],
                  'n/a' if height_report['delta_sigma_mm'] is None
                  else '{:.1f}'.format(height_report['delta_sigma_mm']),
                  'n/a' if height_report['prediction_sigma_mm'] is None
                  else '{:.1f}'.format(height_report['prediction_sigma_mm'])))
    if holdout is not None:
        print('holdout (translation fit): {} point(s), rms {:.2f} mm, '
              'max {:.2f} mm'.format(
                  holdout.samples, holdout.rms_mm, holdout.max_mm))
    print('recommendation: {}'.format(model))
    for reason in reasons:
        print('  - {}'.format(reason))
    if model == 'translation' and translation is not None:
        print('suggested view_bias offset_m: [{}]'.format(
            ', '.join('{:.4f}'.format(float(value))
                      for value in translation.offset_m)))
    elif model == 'similarity' and similarity is not None:
        print('a similarity correction is needed (scale {:.4f}, rotation '
              '{:.2f} deg); the cell registry has no block for it yet'.format(
                  similarity.scale, similarity.rotation_deg))
    return 0


if __name__ == '__main__':
    sys.exit(main())
