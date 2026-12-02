# Offline servo tracker evaluation

Generated 2026-12-02T12:20:25+00:00 by `scripts/eval_tracker.py`. Offline only: no camera, arm, DDS or motion.

## Measurements per segmentation inference size

| seg imgsz | frames | ok | coverage | centre med mm | centre p95 mm | yaw med deg | time p50 ms | time p95 ms |
|---|---|---|---|---|---|---|---|---|
| 640 | 81 | 61 | 75% | 0.86 | 2.20 | 0.38 | 16.1 | 17.9 |
| 480 | 81 | 61 | 75% | 0.59 | 2.44 | 0.39 | 15.9 | 16.7 |
| 384 | 81 | 53 | 65% | 0.68 | 1.94 | 0.23 | 15.9 | 17.3 |

## Tracker on the 4 fps sweep (250 ms)

| mode | frames | tracker error med mm | tracker p95 mm | tracker yaw med deg |
|---|---|---|---|---|
| measured | 61 | 0.98 | 5.96 | 0.38 |
| coasted | 14 | 2.84 | 83.47 | 1.22 |
| lost | 6 | 15.78 | 83.04 | 77.80 |
| zero-order hold | 81 | 0.95 | 18.32 | 0.54 |

Valid targets: 75/81 frames (`coasted` means the measurement failed but the track is still within the lost window).

## Prediction horizon (fresh tracker per row, ZOH baseline)

| horizon | samples | tracker med mm | tracker p95 mm | ZOH med mm | ZOH p95 mm | median improvement |
|---|---|---|---|---|---|---|
| 0.25s | 50 | 1.49 | 30.02 | 1.04 | 6.58 | 0.7x |
| 0.50s | 47 | 1.51 | 56.95 | 0.93 | 23.35 | 0.6x |

## Lost frames

frame_0046, frame_0079, frame_0090, frame_0117, frame_0122, frame_0123

## Environment

* labels: `labels.jsonl`
* tracker: coast 0.30 s, lost 0.80 s, hold below 0.015 m/s, coast hold True
* segmentation sizes: 640, 480, 384
