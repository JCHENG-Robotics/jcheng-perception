# Offline tray-target benchmark

This bench compares the tray target sources that feed the servo loop on one
labelled frame set. It is offline only: no camera, no arm, no DDS, no motion.
The reference labels are known-rectangle detector measurements, not human
clicks (see the limits below).

## Data

| set | frames | role |
|---|---|---|
| sweep | 168 (45 s, 4 fps, operator-moved tray) | train/val, split by frame index < 120 / >= 120 |
| cross-session | 9 original session frames | test, never trained on |
| negatives | 3 chessboard frames | segmentation hard cases, no pose labels |

`scripts/auto_label_keypoints.py` turns the accepted known-rectangle fits into
4-corner labels. Gates: `edge_rms <= 2 mm`, `reprojection <= 1.5 px`,
`min(inliers) >= 30`, tray-white fraction >= 0.5, known 128 x 86 mm
dimensions. A zero-RMS fit is accepted: a seed edge parallel to the true edge
finds a constant offset and the samples stay collinear. Occluded corners keep
their geometric position; a low `corner_tray_fraction` is a review hint, not a
hidden keypoint.

The tray is a clear shell with a white grid insert, so the labelled 128 x 86
top face has a faint outer boundary and a high-contrast inner grid. That is
the dominant accuracy limit for any appearance model here.

## Sources

| source | mechanism | notes |
|---|---|---|
| `production` | `servo_observation.top_observation`: colour contour -> plane min-area rect -> long-axis vote | the live fused producer; 99 % coverage, no edge fit |
| `colour-fit` | the same colour contour as a seed, then the two-edge known-rectangle fit | fails when the contour seed is biased by occlusion |
| `seg-fit` | YOLO segmentation mask -> plane seed -> the same edge fit | best precision/coverage trade-off today |
| `keypoint` | YOLO11n-pose 4-corner model, corners straight from the network | fastest, 100 % coverage, 4.6 px median |
| `keypoint-fit` | the keypoint corners as a seed, then the edge fit | edge fit rescues precision, seed yaw gate limits coverage |

## Metrics

All scoring is in the undistorted top-camera pixel frame and
symmetry-invariant (the tray is unchanged by a half turn or a reflection).
Occluded corners are excluded by the label visibility flags. `corner med/p95`
is the per-frame median/max corner residual; `centre med` is the planar
cell-frame error; `yaw med` is modulo pi.

## Reproduce

```bash
python3 scripts/auto_label_keypoints.py \
  --frames ~/yolo-session-20261201/tray_sweep_20261202 \
  --detections ~/yolo-session-20261201/sweep_detections \
  --raw-root ~/yolo-session-20261201/dataset_raw \
  --test-detections ~/yolo-session-20261201/detector_runs \
  --out ~/datasets/tray_pose_20261202

~/.venvs/jcheng-perception-gpu/bin/python scripts/train_tray_pose.py \
  --data ~/datasets/tray_pose_20261202/data.yaml \
  --out /opt/jcheng/models/tray_pose_20261202 --epochs 150

~/.venvs/jcheng-perception-gpu/bin/python scripts/eval_track.py \
  --labels ~/datasets/tray_pose_20261202/labels.jsonl \
  --sources production,colour-fit,seg-fit,keypoint,keypoint-fit \
  --keypoint-weights /opt/jcheng/models/tray_pose_20261202/best.pt \
  --out evidence/eval_track_20261202
```

## Result (2026-12-02, 90 labelled frames)

| source | ok | corner med px | corner p95 px | centre med mm | yaw med deg | time p50 ms |
|---|---|---|---|---|---|---|
| production | 58/90 | 12.92 | 29.67 | 12.30 | 7.16 | 4.2 |
| colour-fit | 54/90 | 0.56 | 2.04 | 0.82 | 0.34 | 21.2 |
| seg-fit | 68/90 | 0.62 | 1.49 | 0.86 | 0.40 | 30.4 |
| keypoint | 90/90 | 4.64 | 16.18 | - | - | 9.4 |
| keypoint-fit | 53/90 | 0.66 | 1.78 | 0.74 | 0.31 | 28.9 |

Cross-session test split: `seg-fit` 7/9 at 0.99 px median, `keypoint` 9/9 at
6.74 px, `colour-fit` 3/9, `production` 7/9 at 5.25 px (86 px p95).

## ROI-crop result (2026-12-02, second iteration)

A fixed-scale crop dataset (2.5x the tray box, 96-320 px, resized to 640)
and a crop-trained YOLO11n-pose model were added to test whether the 640
full-frame limit was resolution. It is not: `keypoint-crop` is 5.01 px median
/ 19.35 px p95 (train 4.53, val 11.68, test 6.60), slightly worse than the
full-frame model and twice as slow. On the crop val/test images themselves the
model is 36.8 / 19.1 crop-pixels off, so the limit is the low-contrast outer
rim and the 68 training frames, not the object's pixel size. Corner
regression is a coarse source (seed/tracking) on this object; sub-pixel pose
still comes from the known-rectangle edge fit.

## Limits

* The reference is a detector measurement, so the `*-fit` rows measure
  agreement with that fit, not absolute accuracy. The cross-session split
  is the only set whose frames the models never saw.
* The 90 labelled frames are the frames where the whole-table search fit
  succeeded; the other 49 sweep frames have no reference and are not scored.
* Timings are on the laptop RTX 3060, not the Orin AGX.
* No hardware validation is claimed here. P4/P5 still need a separate,
  authorized session.
