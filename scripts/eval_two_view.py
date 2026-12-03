#!/usr/bin/env python3
"""Offline two-view agreement from a `live_fused_target.py --view-log` file.

The P3 question is whether the top (seg/edge fit) and the wrist (depth/plane)
measure the same tray pose within 15 mm. This tool pairs the per-frame view
records, reports the disagreement distribution overall and per joint pose
(a pose change of > 5 deg starts a new group), and prints the signed offset in
cell x/y so a depth-scale or chain bias is visible.

It never touches a camera, the gateway or the arm. Example:

    python3 scripts/eval_two_view.py \
      --log /tmp/servo_views.jsonl --out evidence/two_view_20261203
"""

from __future__ import annotations

import argparse
import collections
import datetime
import json
import math
import os
import re

import numpy as np

POSE_CHANGE_DEG = 5.0


def _percentiles(values):
    """Return count/median/p95/max for a list of floats."""
    array = np.asarray([value for value in values if value is not None],
                       dtype=np.float64)
    if array.size == 0:
        return {'n': 0, 'median': None, 'p95': None, 'max': None}
    return {
        'n': int(array.size),
        'median': float(np.median(array)),
        'p95': float(np.percentile(array, 95)),
        'max': float(np.max(array)),
    }


def yaw_error_deg(first_deg, second_deg):
    """Return the rectangle yaw difference modulo pi in degrees."""
    difference = math.radians(float(first_deg) - float(second_deg))
    return math.degrees(abs((difference + math.pi / 2.0) % math.pi
                            - math.pi / 2.0))


def pair_record(record):
    """Return the paired difference for one log record, or None."""
    top = record.get('top') or {}
    wrist = record.get('wrist') or {}
    if not top.get('ok') or not wrist.get('ok'):
        return None
    top_position = np.asarray(top['position_m'][:2], dtype=np.float64)
    wrist_position = np.asarray(wrist['position_m'][:2], dtype=np.float64)
    delta = wrist_position - top_position
    return {
        'stamp_ns': record.get('stamp_ns'),
        'frame_index': record.get('frame_index'),
        'dx_mm': float(delta[0] * 1e3),
        'dy_mm': float(delta[1] * 1e3),
        'distance_mm': float(np.linalg.norm(delta) * 1e3),
        'yaw_error_deg': yaw_error_deg(wrist.get('yaw_deg', 0.0),
                                       top.get('yaw_deg', 0.0)),
        'top_depth_m': top.get('depth_m'),
        'wrist_depth_m': wrist.get('depth_m'),
        'joints_rad': record.get('joints_rad'),
    }


def pose_groups(pairs, change_deg=POSE_CHANGE_DEG):
    """Split paired records into groups when the joint pose changes."""
    groups = []
    current = []
    anchor = None
    for pair in pairs:
        joints = pair.get('joints_rad')
        if not joints:
            continue
        if anchor is None or max(
                abs(float(a) - float(b))
                for a, b in zip(joints, anchor)) > math.radians(change_deg):
            if current:
                groups.append(current)
            current = []
            anchor = joints
        current.append(pair)
    if current:
        groups.append(current)
    return groups


def _gate(summary, gate_mm, gate_deg):
    """Return the fraction within the gate for a list of pairs."""
    values = [pair for pair in summary if pair is not None]
    if not values:
        return 0.0
    within = sum(1 for pair in values
                 if pair['distance_mm'] <= gate_mm
                 and pair['yaw_error_deg'] <= gate_deg)
    return within / float(len(values))


def _reason_family(reason):
    """Collapse a rejection reason to its numeric-free family."""
    text = str(reason).split(' (')[0]
    text = re.sub(r'-?\d+(?:\.\d+)?', 'N', text)
    return ' '.join(text.split())


def summarize(log_path, gate_mm=30.0, gate_deg=15.0, p3_mm=15.0):
    """Read a view log and return ``(metrics, pairs)``."""
    records = []
    with open(log_path, encoding='utf-8') as handle:
        for line in handle:
            line = line.strip()
            if line:
                records.append(json.loads(line))
    pairs = []
    top_only = 0
    wrist_only = 0
    neither = 0
    top_errors = collections.Counter()
    wrist_errors = collections.Counter()
    for record in records:
        top = record.get('top') or {}
        wrist = record.get('wrist') or {}
        if not top.get('ok'):
            top_errors[_reason_family(top.get('error', ''))] += 1
        if not wrist.get('ok'):
            wrist_errors[_reason_family(wrist.get('error', ''))] += 1
        if top.get('ok') and wrist.get('ok'):
            pairs.append(pair_record(record))
        elif top.get('ok'):
            top_only += 1
        elif wrist.get('ok'):
            wrist_only += 1
        else:
            neither += 1
    groups = pose_groups(pairs)
    distances = [pair['distance_mm'] for pair in pairs]
    yaw_errors = [pair['yaw_error_deg'] for pair in pairs]
    per_pose = []
    for index, group in enumerate(groups):
        group_distances = [pair['distance_mm'] for pair in group]
        per_pose.append({
            'index': index,
            'frames': len(group),
            'distance_mm': _percentiles(group_distances),
            'yaw_error_deg': _percentiles(
                [pair['yaw_error_deg'] for pair in group]),
            'median_dx_mm': float(np.median(
                [pair['dx_mm'] for pair in group])),
            'median_dy_mm': float(np.median(
                [pair['dy_mm'] for pair in group])),
            'within_p3_15mm': bool(
                group_distances and np.median(group_distances) <= p3_mm),
            'within_gate': _gate(group, gate_mm, gate_deg),
        })
    metrics = {
        'created': datetime.datetime.now(
            datetime.timezone.utc).isoformat(timespec='seconds'),
        'log': os.path.basename(log_path),
        'records': len(records),
        'both_ok': len(pairs),
        'top_only': top_only,
        'wrist_only': wrist_only,
        'neither': neither,
        'distance_mm': _percentiles(distances),
        'yaw_error_deg': _percentiles(yaw_errors),
        'dx_mm': _percentiles([pair['dx_mm'] for pair in pairs]),
        'dy_mm': _percentiles([pair['dy_mm'] for pair in pairs]),
        'gate': {'distance_mm': gate_mm, 'yaw_deg': gate_deg,
                 'fraction': _gate(pairs, gate_mm, gate_deg)},
        'p3_mm': p3_mm,
        'poses': len(per_pose),
        'per_pose': per_pose,
        'top_rejections': dict(top_errors),
        'wrist_rejections': dict(wrist_errors),
    }
    return metrics, pairs


def write_report(path, metrics):
    """Write the markdown summary."""
    lines = [
        '# Two-view agreement (top vs wrist)',
        '',
        'Generated by `scripts/eval_two_view.py` from `{}`. Offline only.'
        .format(metrics['log']),
        '',
        '| frames | both ok | top only | wrist only | neither |',
        '|---|---|---|---|---|',
        '| {} | {} | {} | {} | {} |'.format(
            metrics['records'], metrics['both_ok'], metrics['top_only'],
            metrics['wrist_only'], metrics['neither']),
        '',
        '## Disagreement (wrist - top)',
        '',
        '| quantity | n | median | p95 | max |',
        '|---|---|---|---|---|',
    ]
    for key, label in (('distance_mm', 'planar distance mm'),
                       ('yaw_error_deg', 'yaw error deg'),
                       ('dx_mm', 'signed dx mm'),
                       ('dy_mm', 'signed dy mm')):
        block = metrics[key]
        lines.append('| {} | {} | {} | {} | {} |'.format(
            label, block['n'], _fmt(block['median']),
            _fmt(block['p95']), _fmt(block['max'])))
    lines.extend([
        '',
        'Within the {} mm / {} deg fusion gate: {:.0f}%.'.format(
            _fmt(metrics['gate']['distance_mm'], 1),
            _fmt(metrics['gate']['yaw_deg'], 1),
            100.0 * metrics['gate']['fraction']),
        '',
        '## Per pose (a > 5 deg joint change starts a new group)',
        '',
        '| pose | frames | distance med mm | distance p95 mm | yaw med deg | '
        'dx med mm | dy med mm | within P3 15 mm |',
        '|---|---|---|---|---|---|---|---|',
    ])
    for pose in metrics['per_pose']:
        lines.append('| {} | {} | {} | {} | {} | {} | {} | {} |'.format(
            pose['index'], pose['frames'],
            _fmt(pose['distance_mm']['median']),
            _fmt(pose['distance_mm']['p95']),
            _fmt(pose['yaw_error_deg']['median']),
            _fmt(pose['median_dx_mm']),
            _fmt(pose['median_dy_mm']),
            'yes' if pose['within_p3_15mm'] else 'no'))
    lines.extend(['', '## Rejections', ''])
    if metrics['top_rejections']:
        lines.append('* top: ' + ', '.join(
            '{} x{}'.format(reason, count)
            for reason, count in sorted(metrics['top_rejections'].items())))
    else:
        lines.append('* top: none')
    if metrics['wrist_rejections']:
        lines.append('* wrist: ' + ', '.join(
            '{} x{}'.format(reason, count)
            for reason, count in sorted(metrics['wrist_rejections'].items())))
    else:
        lines.append('* wrist: none')
    lines.append('')
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write('\n'.join(lines))


def _fmt(value, digits=2):
    if value is None:
        return '-'
    return '{:.{digits}f}'.format(float(value), digits=digits)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--gate-mm', type=float, default=30.0)
    parser.add_argument('--gate-deg', type=float, default=15.0)
    parser.add_argument('--p3-mm', type=float, default=15.0)
    args = parser.parse_args(argv)
    metrics, _ = summarize(args.log, args.gate_mm, args.gate_deg, args.p3_mm)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, 'metrics.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(metrics, handle, indent=2, sort_keys=True)
    write_report(os.path.join(args.out, 'report.md'), metrics)
    print(json.dumps({
        'records': metrics['records'],
        'both_ok': metrics['both_ok'],
        'distance_median_mm': metrics['distance_mm']['median'],
        'poses': metrics['poses'],
        'within_gate': metrics['gate']['fraction'],
    }, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
