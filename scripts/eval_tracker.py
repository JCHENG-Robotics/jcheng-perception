#!/usr/bin/env python3
"""Offline evaluation of the servo tracker on the sweep sequence.

The sweep is 4 fps (250 ms apart), so it is a coarse but real moving-target
sequence. The script runs `seg-fit` on every labelled sweep frame at one or
more segmentation inference sizes, then asks two questions:

1. **Coasting** - if a frame's measurement fails, does the tracker bridge it
   with a bounded, accurate prediction instead of dropping the target?
2. **Prediction** - does predicting 250/500 ms ahead beat holding the last
   measurement? That is the lag the 5 Hz loop carries today.

The reference is the labelled tray pose. No camera, arm, DDS or motion is
used.

Example:
    ~/.venvs/jcheng-perception-gpu/bin/python scripts/eval_tracker.py \
      --labels ~/datasets/tray_pose_20261202/labels.jsonl \
      --seg-imgsz-list 640,480,384 \
      --out evidence/servo_tracker_20261202
"""

from __future__ import annotations

import argparse
import collections
import datetime
import json
import os
import re
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.dirname(os.path.abspath(__file__))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
for path in (SCRIPTS, CORE):
    if path not in sys.path:
        sys.path.insert(0, path)

import eval_track  # noqa: E402
from jcheng_perception_core.servo_tracker import (  # noqa: E402
    PoseTracker,
    TrackerError,
)
from jcheng_perception_core.track_eval import (  # noqa: E402
    pose_error,
    summarize,
    yaw_error_rad,
)

SWEEP_PERIOD_S = 0.25
FRAME_PATTERN = re.compile(r'^frame_(\d+)$')


def sweep_sequence(labels):
    """Return ``[(stamp_ns, label)]`` for the sweep frames, sorted.

    Only frames named ``frame_NNNN`` belong to the 4 fps sweep; the
    cross-session images are single snapshots and are skipped.
    """
    sequence = []
    for label in labels:
        match = FRAME_PATTERN.match(label.name)
        if not match:
            continue
        stamp_ns = int(round(int(match.group(1)) * SWEEP_PERIOD_S * 1e9))
        sequence.append((stamp_ns, label))
    sequence.sort(key=lambda item: item[0])
    return sequence


def run_measurement(source, label, camera_matrix, cell_from_camera,
                    distortion):
    """Run ``seg-fit`` on one frame; return ``(ok, pose, error, elapsed_ms)``."""
    import cv2

    context = {'seg': source, 'distortion': distortion}
    image = cv2.imread(label.image)
    start = time.perf_counter()
    try:
        _, centre, yaw, _ = eval_track.run_source(
            'seg-fit', image, label, camera_matrix, cell_from_camera,
            context)
    except Exception as error:  # noqa: BLE001 - bench isolation
        return False, None, str(error)[:120], (
            time.perf_counter() - start) * 1e3
    return True, (np.asarray(centre, dtype=np.float64), float(yaw)), None, (
        time.perf_counter() - start) * 1e3


def tracker_pass(measurements, labels, tracker_args,
                 hold_below_mps=0.0, coast_hold=True):
    """Feed the measurement stream through a tracker.

    ``measurements`` is ``[(stamp_ns, ok, pose, error)]``. On a failed frame
    the tracker predicts; when it has no valid track the frame is counted as
    lost. Returns per-frame records and aggregate metrics.
    """
    tracker = PoseTracker(**tracker_args)
    records = []
    last_pose = None
    for (stamp_ns, ok, pose, error), label in zip(measurements, labels):
        mode = 'measured'
        state = None
        if ok:
            state = tracker.update(pose[0], pose[1], stamp_ns)
            last_pose = pose
        else:
            try:
                # A missed measurement is not evidence of continued motion:
                # hold the last filtered pose unless extrapolation is asked
                # for explicitly. Extrapolating a hand-moved target that just
                # stopped overshoots by 25-70 mm in this sweep.
                gate = (float('inf') if coast_hold else hold_below_mps)
                state = tracker.predict(stamp_ns, hold_below_mps=gate)
            except TrackerError:
                state = None
        if state is None:
            mode = 'lost'
        elif not ok:
            mode = 'coasted' if state.valid else 'lost'
        record = {
            'name': label.name,
            'stamp_ns': stamp_ns,
            'mode': mode,
            'coasting': bool(state.coasting) if state is not None else None,
            'source_age_s': (float(state.source_age_s)
                             if state is not None else None),
            'measurement_error': error,
        }
        if state is not None:
            planar, yaw = pose_error(
                state.position_m, state.yaw_rad, label.center_m,
                label.yaw_rad)
            record['tracker_mm'] = planar
            record['tracker_yaw_deg'] = yaw
        if last_pose is not None:
            planar, yaw = pose_error(
                last_pose[0], last_pose[1], label.center_m, label.yaw_rad)
            record['zoh_mm'] = planar
            record['zoh_yaw_deg'] = yaw
        records.append(record)
    metrics = {}
    for mode in ('measured', 'coasted', 'lost'):
        subset = [record for record in records if record['mode'] == mode]
        metrics[mode] = {
            'frames': len(subset),
            'tracker_mm': summarize(
                [record.get('tracker_mm') for record in subset]),
            'tracker_yaw_deg': summarize(
                [record.get('tracker_yaw_deg') for record in subset]),
        }
    metrics['zoh_mm'] = summarize(
        [record.get('zoh_mm') for record in records])
    metrics['zoh_yaw_deg'] = summarize(
        [record.get('zoh_yaw_deg') for record in records])
    metrics['valid_frames'] = sum(
        1 for record in records if record['mode'] != 'lost')
    metrics['frames'] = len(records)
    return records, metrics


def horizon_pass(measurements, labels, tracker_args, horizon_steps=(1, 2),
                 hold_below_mps=0.0):
    """Predict from each measurement to later frames and compare with ZOH.

    For every measured frame ``i`` and step ``k``, a fresh tracker is fed
    measurements ``0..i`` and asked for the pose at frame ``i + k``. The
    zero-order-hold baseline is the measurement at ``i`` itself.
    """
    results = collections.defaultdict(lambda: {'tracker_mm': [],
                                               'tracker_yaw_deg': [],
                                               'zoh_mm': [],
                                               'zoh_yaw_deg': []})
    for index, (stamp_ns, ok, pose, _) in enumerate(measurements):
        if not ok:
            continue
        tracker = PoseTracker(**tracker_args)
        for prior_stamp, prior_ok, prior_pose, _ in measurements[:index + 1]:
            if prior_ok:
                tracker.update(prior_pose[0], prior_pose[1], prior_stamp)
        if tracker.state is None:
            continue
        for step in horizon_steps:
            target = index + step
            if target >= len(measurements):
                continue
            target_stamp = measurements[target][0]
            horizon_s = (target_stamp - stamp_ns) / 1e9
            if horizon_s <= 0.0 or horizon_s > 0.6:
                continue
            state = tracker.predict(
                target_stamp, hold_below_mps=hold_below_mps)
            label = labels[target]
            planar, yaw = pose_error(
                state.position_m, state.yaw_rad, label.center_m,
                label.yaw_rad)
            hold_mm, hold_yaw = pose_error(
                pose[0], pose[1], label.center_m, label.yaw_rad)
            bucket = results[round(horizon_s, 2)]
            bucket['tracker_mm'].append(planar)
            bucket['tracker_yaw_deg'].append(yaw)
            bucket['zoh_mm'].append(hold_mm)
            bucket['zoh_yaw_deg'].append(hold_yaw)
    summary = {}
    for horizon, values in sorted(results.items()):
        summary['{:.2f}s'.format(horizon)] = {
            'samples': len(values['tracker_mm']),
            'tracker_mm': summarize(values['tracker_mm']),
            'tracker_yaw_deg': summarize(values['tracker_yaw_deg']),
            'zoh_mm': summarize(values['zoh_mm']),
            'zoh_yaw_deg': summarize(values['zoh_yaw_deg']),
        }
    return summary


def build_measurements(source, sequence, camera_matrix, cell_from_camera,
                       distortion):
    """Run ``seg-fit`` over the sequence and return the measurement stream."""
    measurements = []
    per_frame = []
    for stamp_ns, label in sequence:
        ok, pose, error, elapsed_ms = run_measurement(
            source, label, camera_matrix, cell_from_camera, distortion)
        measurements.append((stamp_ns, ok, pose, error))
        record = {'name': label.name, 'ok': ok, 'time_ms': elapsed_ms}
        if ok and error is None:
            planar, yaw = pose_error(
                pose[0], pose[1], label.center_m, label.yaw_rad)
            record['centre_mm'] = planar
            record['yaw_deg'] = yaw
        else:
            record['reason'] = error or 'unknown'
        per_frame.append(record)
    return measurements, per_frame


def summarize_measurements(per_frame):
    """Return coverage, pose error and timing for one segmentation size."""
    ok = [record for record in per_frame if record['ok']]
    return {
        'frames': len(per_frame),
        'ok': len(ok),
        'coverage': len(ok) / float(len(per_frame)) if per_frame else 0.0,
        'centre_mm': summarize([record.get('centre_mm') for record in ok]),
        'yaw_deg': summarize([record.get('yaw_deg') for record in ok]),
        'time_ms': summarize([record['time_ms'] for record in per_frame]),
        'failure_reasons': dict(collections.Counter(
            eval_track.reason_family(record['reason'])
            for record in per_frame if not record['ok'])),
    }


def write_report(path, imgsz_results, tracker_metrics, tracker_records,
                 horizon, args):
    """Write the markdown summary."""
    lines = [
        '# Offline servo tracker evaluation',
        '',
        'Generated {} by `scripts/eval_tracker.py`. Offline only: no camera, '
        'arm, DDS or motion.'.format(
            datetime.datetime.now(datetime.timezone.utc).isoformat(
                timespec='seconds')),
        '',
        '## Measurements per segmentation inference size',
        '',
        '| seg imgsz | frames | ok | coverage | centre med mm | '
        'centre p95 mm | yaw med deg | time p50 ms | time p95 ms |',
        '|---|---|---|---|---|---|---|---|---|',
    ]
    for imgsz, summary in imgsz_results.items():
        lines.append('| {} | {} | {} | {:.0f}% | {} | {} | {} | {} | {} |'
                     .format(
                         imgsz, summary['frames'], summary['ok'],
                         100.0 * summary['coverage'],
                         _value(summary['centre_mm'], 'median'),
                         _value(summary['centre_mm'], 'p95'),
                         _value(summary['yaw_deg'], 'median'),
                         _value(summary['time_ms'], 'median', 1),
                         _value(summary['time_ms'], 'p95', 1)))
    lines.extend([
        '',
        '## Tracker on the 4 fps sweep (250 ms)',
        '',
        '| mode | frames | tracker error med mm | tracker p95 mm | '
        'tracker yaw med deg |',
        '|---|---|---|---|---|',
    ])
    for mode in ('measured', 'coasted', 'lost'):
        block = tracker_metrics[mode]
        lines.append('| {} | {} | {} | {} | {} |'.format(
            mode, block['frames'],
            _value(block['tracker_mm'], 'median'),
            _value(block['tracker_mm'], 'p95'),
            _value(block['tracker_yaw_deg'], 'median')))
    lines.extend([
        '| zero-order hold | {} | {} | {} | {} |'.format(
            tracker_metrics['frames'],
            _value(tracker_metrics['zoh_mm'], 'median'),
            _value(tracker_metrics['zoh_mm'], 'p95'),
            _value(tracker_metrics['zoh_yaw_deg'], 'median')),
        '',
        'Valid targets: {}/{} frames (`coasted` means the measurement failed '
        'but the track is still within the lost window).'.format(
            tracker_metrics['valid_frames'], tracker_metrics['frames']),
        '',
        '## Prediction horizon (fresh tracker per row, ZOH baseline)',
        '',
        '| horizon | samples | tracker med mm | tracker p95 mm | '
        'ZOH med mm | ZOH p95 mm | median improvement |',
        '|---|---|---|---|---|---|---|',
    ])
    for horizon_key, block in horizon.items():
        improvement = (block['zoh_mm']['median'] / block['tracker_mm']['median']
                       if block['tracker_mm']['median'] else 0.0)
        lines.append('| {} | {} | {} | {} | {} | {} | {:.1f}x |'.format(
            horizon_key, block['samples'],
            _value(block['tracker_mm'], 'median'),
            _value(block['tracker_mm'], 'p95'),
            _value(block['zoh_mm'], 'median'),
            _value(block['zoh_mm'], 'p95'), improvement))
    lost = [record for record in tracker_records
            if record['mode'] == 'lost']
    lines.extend([
        '',
        '## Lost frames',
        '',
        '{}'.format(', '.join(record['name'] for record in lost) or 'none'),
        '',
        '## Environment',
        '',
        '* labels: `{}`'.format(os.path.basename(args.labels)),
        '* tracker: coast {:.2f} s, lost {:.2f} s, hold below {:.3f} m/s, '
        'coast hold {}'.format(args.coast_s, args.lost_s,
                               args.hold_below_mps, args.coast_hold),
        '* segmentation sizes: {}'.format(
            ', '.join(str(value) for value in imgsz_results)),
        '',
    ])
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write('\n'.join(lines))


def _value(summary, key, digits=2):
    value = (summary or {}).get(key)
    if value is None:
        return '-'
    return '{:.{digits}f}'.format(value, digits=digits)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--labels', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--config', default=eval_track.DEFAULT_CONFIG)
    parser.add_argument('--intrinsics', default=eval_track.DEFAULT_INTRINSICS)
    parser.add_argument('--seg-weights',
                        default='/opt/jcheng/models/tray_seg_20261202_v2/'
                                'best.pt')
    parser.add_argument('--seg-imgsz-list', default='640,480,384')
    parser.add_argument('--tracker-imgsz', type=int, default=640)
    parser.add_argument('--conf', type=float, default=0.25)
    parser.add_argument('--device', default='0')
    parser.add_argument('--coast-s', type=float, default=0.30)
    parser.add_argument('--lost-s', type=float, default=0.80)
    parser.add_argument('--accel-sigma', type=float, default=0.05)
    parser.add_argument('--hold-below-mps', type=float, default=0.015)
    parser.add_argument('--coast-hold', action=argparse.BooleanOptionalAction,
                        default=True,
                        help='hold instead of extrapolating across missed '
                             'measurements')
    parser.add_argument('--yaw-accel-sigma', type=float, default=2.0)
    parser.add_argument('--velocity-sigma', type=float, default=0.05)
    parser.add_argument('--yaw-rate-sigma', type=float, default=0.2)
    args = parser.parse_args(argv)
    imgsz_list = [int(value) for value in args.seg_imgsz_list.split(',')
                  if value.strip()]
    if args.tracker_imgsz not in imgsz_list:
        raise SystemExit('tracker imgsz must be one of the measured sizes')

    import cv2

    camera_matrix, distortion = eval_track.load_intrinsics(args.intrinsics)
    try:
        cell_from_camera = eval_track.transform_between(
            eval_track.load_cell_frame(args.config), 'cell',
            'camera_color_optical_frame')
    except eval_track.CellFrameError as error:
        raise SystemExit('cannot compose cell -> camera: {}'.format(error))
    labels = eval_track.load_labels(args.labels)
    sequence = sweep_sequence(labels)
    if not sequence:
        raise SystemExit('no sweep frames in the labels')
    os.makedirs(args.out, exist_ok=True)
    tracker_args = {
        'coast_s': args.coast_s, 'lost_s': args.lost_s,
        'accel_sigma_mps2': args.accel_sigma,
        'yaw_accel_sigma_rad_s2': args.yaw_accel_sigma,
        'velocity_sigma_mps': args.velocity_sigma,
        'yaw_rate_sigma_rad_s': args.yaw_rate_sigma,
    }

    imgsz_results = {}
    streams = {}
    for imgsz in imgsz_list:
        source = eval_track.SegSource(
            args.seg_weights, args.conf, args.device, distortion,
            imgsz=imgsz)
        measurements, per_frame = build_measurements(
            source, sequence, camera_matrix, cell_from_camera, distortion)
        streams[imgsz] = (measurements, per_frame)
        imgsz_results[imgsz] = summarize_measurements(per_frame)

    measurements, per_frame = streams[args.tracker_imgsz]
    ordered_labels = [label for _, label in sequence]
    tracker_records, tracker_metrics = tracker_pass(
        measurements, ordered_labels, tracker_args,
        hold_below_mps=args.hold_below_mps, coast_hold=args.coast_hold)
    horizon = horizon_pass(
        measurements, ordered_labels, tracker_args,
        hold_below_mps=args.hold_below_mps)

    with open(os.path.join(args.out, 'stream.jsonl'), 'w',
              encoding='utf-8') as handle:
        for record in tracker_records:
            handle.write(json.dumps(record, sort_keys=True) + '\n')
    metrics = {
        'created': datetime.datetime.now(
            datetime.timezone.utc).isoformat(timespec='seconds'),
        'labels': {'name': os.path.basename(args.labels),
                   'sha256': eval_track.file_sha256(args.labels)},
        'sweep_period_s': SWEEP_PERIOD_S,
        'frames': len(sequence),
        'segmentation': {str(key): value
                         for key, value in imgsz_results.items()},
        'tracker': {'imgsz': args.tracker_imgsz, 'coast_s': args.coast_s,
                    'lost_s': args.lost_s,
                    'hold_below_mps': args.hold_below_mps,
                    'coast_hold': bool(args.coast_hold),
                    'accel_sigma_mps2': args.accel_sigma,
                    'yaw_accel_sigma_rad_s2': args.yaw_accel_sigma,
                    'metrics': tracker_metrics},
        'horizon': horizon,
        'models': {'seg': eval_track.artifact(args.seg_weights)},
    }
    with open(os.path.join(args.out, 'metrics.json'), 'w',
              encoding='utf-8') as handle:
        json.dump(metrics, handle, indent=2, sort_keys=True)
    write_report(os.path.join(args.out, 'report.md'), imgsz_results,
                 tracker_metrics, tracker_records, horizon, args)
    print(json.dumps({
        'segmentation': {str(key): {
            'ok': value['ok'], 'frames': value['frames'],
            'centre_median_mm': value['centre_mm']['median'],
            'time_median_ms': value['time_ms']['median'],
        } for key, value in imgsz_results.items()},
        'tracker': {
            mode: tracker_metrics[mode]['frames']
            for mode in ('measured', 'coasted', 'lost')},
        'valid_frames': tracker_metrics['valid_frames'],
        'horizon': {key: {
            'samples': value['samples'],
            'tracker_median_mm': value['tracker_mm']['median'],
            'zoh_median_mm': value['zoh_mm']['median'],
        } for key, value in horizon.items()},
    }, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
