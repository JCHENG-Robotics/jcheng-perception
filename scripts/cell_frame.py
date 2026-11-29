#!/usr/bin/env python3
"""Validate and compose the fixed-cell world frame registry."""

import argparse
import datetime
import json
import os
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

from jcheng_perception_core.cell_fit import (  # noqa: E402
    CellFitError,
    fit_cell_transform,
    load_touch_points,
)
from jcheng_perception_core.cell_frame import (  # noqa: E402
    CellFrameError,
    load_cell_frame,
    missing_evidence,
    parse_cell_frame,
    summarize,
    transform_between,
)

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.example.yaml')


def _load(path):
    """Load a registry, printing a diagnostic and returning None on error."""
    try:
        return load_cell_frame(path)
    except (OSError, CellFrameError) as error:
        print('invalid: {}'.format(error), file=sys.stderr)
        return None


def _cmd_validate(args):
    """Print the registry summary and return an exit code."""
    cell = _load(args.config)
    if cell is None:
        return 1
    summary = summarize(cell)
    if args.check_evidence:
        summary['missing_evidence'] = missing_evidence(cell, ROOT)
    if args.json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        print('cell:  {}'.format(cell.cell_id))
        print('root:  {}  base: {}  basis: {}'.format(
            cell.root_frame, cell.base_frame, cell.basis))
        print('edges: {}'.format(len(cell.edges)))
        for edge in cell.edges:
            print('  {:<24} {:<20} {:<10} {}'.format(
                edge.label, edge.method, edge.calibration_id,
                edge.verification))
        if not cell.complete:
            print('note:  registry is incomplete (template or unmeasured)')
        if summary.get('missing_evidence'):
            for item in summary['missing_evidence']:
                print('missing evidence: {}'.format(item), file=sys.stderr)
    if summary.get('missing_evidence'):
        return 1
    return 0


def _format_matrix(matrix):
    """Return a row-major matrix as printable lines."""
    return '\n'.join(
        '  [{}]'.format(', '.join('{:.9f}'.format(value) for value in row))
        for row in matrix)


def _cmd_compose(args):
    """Compose a transform and optionally map one point."""
    cell = _load(args.config)
    if cell is None:
        return 1
    if not cell.complete:
        print('cannot compose: registry has no measured edge', file=sys.stderr)
        return 1
    try:
        transform = transform_between(cell, args.source, args.target)
    except CellFrameError as error:
        print('cannot compose: {}'.format(error), file=sys.stderr)
        return 1
    if args.json:
        payload = {
            'source': args.source,
            'target': args.target,
            'matrix': transform.tolist(),
        }
        if args.point:
            mapped = transform @ np.array([*args.point, 1.0])
            payload['point'] = mapped[:3].tolist()
        print(json.dumps(payload, indent=2, sort_keys=True))
        return 0
    print('T_{}_{}:'.format(args.source, args.target))
    print(_format_matrix(transform))
    if args.point:
        mapped = transform @ np.array([*args.point, 1.0])
        print('point {} -> {}'.format(
            ', '.join('{:.6f}'.format(value) for value in args.point),
            ', '.join('{:.6f}'.format(value) for value in mapped[:3])))
    return 0


def _cmd_fit_touch(args):
    """Fit T_cell_base from touch points and optionally emit a YAML edge."""
    if args.json and args.emit_edge:
        print('--json and --emit-edge are mutually exclusive', file=sys.stderr)
        return 2
    try:
        points, holdout = load_touch_points(args.input)
    except (OSError, CellFitError) as error:
        print('invalid input: {}'.format(error), file=sys.stderr)
        return 1
    if args.holdout:
        if holdout:
            print(
                'input already has a holdout list; drop --holdout',
                file=sys.stderr)
            return 2
        if args.holdout >= len(points):
            print(
                '--holdout must be smaller than the fit point count',
                file=sys.stderr)
            return 2
        holdout = points[-args.holdout:]
        points = points[:-args.holdout]
    try:
        result = fit_cell_transform(points, holdout)
    except CellFitError as error:
        print('cannot fit: {}'.format(error), file=sys.stderr)
        return 1
    if args.emit_edge:
        if not result.holdout_samples:
            print(
                'cannot emit an edge without hold-out points',
                file=sys.stderr)
            return 1
        if not (args.calibration_id and args.date and args.evidence):
            print(
                '--emit-edge requires --calibration-id, --date and '
                '--evidence', file=sys.stderr)
            return 2
        try:
            date = datetime.date.fromisoformat(args.date).isoformat()
        except ValueError:
            print('--date must be YYYY-MM-DD', file=sys.stderr)
            return 2
        parts = args.evidence.replace('\\', '/').split('/')
        if os.path.isabs(args.evidence) or '..' in parts:
            print(
                '--evidence must be repository-relative without ".."',
                file=sys.stderr)
            return 2
        entry = {
            'parent': 'cell',
            'child': 'base_link',
            'method': 'touch_points',
            'calibration_id': args.calibration_id,
            'date': date,
            'evidence': args.evidence,
            'verification': 'Partially verified',
            'matrix': [
                [round(value, 9) for value in row]
                for row in result.matrix.tolist()
            ],
            'residual': {
                'translation_rms_mm': round(result.translation_rms_mm, 6),
                'rotation_rms_deg': round(result.rotation_rms_deg, 6),
                'held_out_max_mm': round(result.holdout_max_mm, 6),
                'samples': result.samples,
            },
            'note': (
                'touch-point fit; rotation_rms_deg is an angular proxy '
                'from point residuals'),
        }
        print(yaml.safe_dump([entry], sort_keys=False))
        return 0
    if args.json:
        print(json.dumps(result.as_dict(), indent=2, sort_keys=True))
        return 0
    print('T_cell_base:')
    print(_format_matrix(result.matrix))
    print('fit: {} points, RMS {:.3f} mm, max {:.3f} mm, '
          'angular proxy {:.3f} deg'.format(
              result.samples, result.translation_rms_mm,
              result.translation_max_mm, result.rotation_rms_deg))
    if result.holdout_samples:
        print('hold-out: {} points, RMS {:.3f} mm, max {:.3f} mm'.format(
            result.holdout_samples, result.holdout_rms_mm,
            result.holdout_max_mm))
    else:
        print('hold-out: none (--emit-edge requires one)')
    return 0


def _cmd_selftest(_args):
    """Run a synthetic registry check without touching a configuration."""

    def edge(parent, child, matrix):
        return {
            'parent': parent,
            'child': child,
            'matrix': np.asarray(matrix).tolist(),
            'method': 'touch_points',
            'calibration_id': 'synthetic',
            'date': '2026-11-29',
            'evidence': 'evidence/calibration_synthetic/README.md',
            'verification': 'Partially verified',
            'residual': {
                'translation_rms_mm': 1.0,
                'rotation_rms_deg': 0.1,
                'held_out_max_mm': 2.0,
                'samples': 6,
            },
        }

    base = np.eye(4)
    base[:3, 3] = [1.0, 2.0, 0.5]
    turn = np.eye(4)
    turn[:3, :3] = [
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ]
    turn[:3, 3] = [0.0, 0.0, 0.1]
    document = {
        'schema': 'jcheng.perception.cell_frame.v1',
        'cell': {
            'id': 'cell_synthetic',
            'root_frame': 'cell',
            'base_frame': 'base_link',
            'basis': 'measured',
        },
        'transforms': [
            edge('cell', 'base_link', base),
            edge('base_link', 'tcp', turn),
        ],
    }
    cell = parse_cell_frame(document)
    expected = base @ turn
    actual = transform_between(cell, 'cell', 'tcp')
    if not np.allclose(actual, expected, atol=1e-12):
        print('selftest failed: composition mismatch', file=sys.stderr)
        return 1
    point = transform_between(cell, 'cell', 'tcp') @ [1.0, 0.0, 0.0, 1.0]
    if not np.allclose(point[:3], [1.0, 3.0, 0.6], atol=1e-12):
        print('selftest failed: point transform mismatch', file=sys.stderr)
        return 1
    print('ok')
    return 0


def _parser():
    """Build the argument parser."""
    parser = argparse.ArgumentParser(
        description=(
            'Validate and compose the fixed-cell world frame registry.'))
    parser.add_argument(
        '--config', default=DEFAULT_CONFIG,
        help='registry YAML (default: config/cell_piper_x.example.yaml)')
    parser.add_argument(
        '--json', action='store_true', help='emit machine-readable JSON')
    subparsers = parser.add_subparsers(dest='command', required=True)

    validate = subparsers.add_parser(
        'validate', help='validate the registry and print a summary')
    validate.add_argument(
        '--check-evidence', action='store_true',
        help='also require every evidence path to exist')
    validate.set_defaults(func=_cmd_validate)

    compose = subparsers.add_parser(
        'compose', help='compose T_source_target from measured edges')
    compose.add_argument('--source', default='cell')
    compose.add_argument('--target', required=True)
    compose.add_argument(
        '--point', nargs=3, type=float, metavar=('X', 'Y', 'Z'),
        help='optional point in the source frame')
    compose.set_defaults(func=_cmd_compose)

    fit_touch = subparsers.add_parser(
        'fit-touch',
        help='fit T_cell_base from a touch-point JSON file')
    fit_touch.add_argument(
        '--input', required=True, help='touch-point JSON file')
    fit_touch.add_argument(
        '--holdout', type=int, default=0,
        help='use the last N points as hold-out when the JSON has none')
    fit_touch.add_argument(
        '--emit-edge', action='store_true',
        help='print a YAML edge block for config/cell_piper_x.yaml')
    fit_touch.add_argument('--calibration-id', default='')
    fit_touch.add_argument('--date', default='')
    fit_touch.add_argument('--evidence', default='')
    fit_touch.set_defaults(func=_cmd_fit_touch)

    selftest = subparsers.add_parser(
        'selftest', help='run a synthetic in-memory check')
    selftest.set_defaults(func=_cmd_selftest)
    return parser


def main(argv=None):
    """Run the CLI and return an exit code."""
    args = _parser().parse_args(argv)
    return args.func(args)


if __name__ == '__main__':
    sys.exit(main())
