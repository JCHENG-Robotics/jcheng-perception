# 2026-12-02 — tray-target offline benchmark (P0) and 4-corner labels (P1)

Status: offline only. No camera, arm, DDS or motion was used; no hardware
validation is claimed. P0 is complete. P1 iteration 1 did **not** meet the
exit criterion (corner median <= 1 px, p95 <= 2 px) and the decision point
resolved towards the segmentation seed + edge fit.

## What was built

* `scripts/auto_label_keypoints.py` — quality-gated 4-corner labels from the
  known-rectangle sweep fits, YOLO-pose dataset (`kpt_shape: [4, 3]`), review
  sheets and worst-first review list.
* `scripts/eval_track.py` — runs `production`, `colour-fit`, `seg-fit`,
  `keypoint` and `keypoint-fit` on the same labels and writes this report.
* `scripts/train_tray_pose.py` — YOLO11n-pose trainer; weights never inside
  the repo.
* `jcheng_perception_core/track_eval.py` — symmetry-invariant corner/pose
  scoring and label serialisation.
* `docs/TRACK_EVAL.md` — bench documentation and reproduce commands.

## Labels

* 168 sweep frames -> 68 train, 13 val (accepted).
* 9 cross-session frames -> test (all accepted).
* Rejected: 49 no detection (whole-table search), 38 tray-white fraction
  below 0.5. A zero-RMS edge fit is accepted (parallel seed, constant
  offset), not treated as a seed lock.
* Dataset lives outside the repository (`~/datasets/tray_pose_20261202`);
  `labels.jsonl` sha256 `b630826fdde5fb63…`, images are 640x480.

## Model

YOLO11n-pose, 150 epochs, imgsz 640, batch 8, `fliplr=0` (a flip mirrors the
corner order), seed 0. Validation pose mAP50 0.913 / mAP50-95 0.806.
Weights: `/opt/jcheng/models/tray_pose_20261202/best.pt`
(sha256 `a3cbbde8b68722b3…`).

## Results

See `report.md` for the generated tables and `metrics.json` for the raw
aggregates.

| source | ok | corner med px | corner p95 px | centre med mm | yaw med deg | time p50 ms |
|---|---|---|---|---|---|---|
| production | 58/90 | 12.92 | 29.67 | 12.30 | 7.16 | 4.2 |
| colour-fit | 54/90 | 0.56 | 2.04 | 0.82 | 0.34 | 21.2 |
| seg-fit | 68/90 | 0.62 | 1.49 | 0.86 | 0.40 | 30.4 |
| keypoint | 90/90 | 4.64 | 16.18 | - | - | 9.4 |
| keypoint-fit | 53/90 | 0.66 | 1.78 | 0.74 | 0.31 | 29.7 |
| keypoint-crop | 90/90 | 5.01 | 19.35 | - | - | 20.2 |

## Findings

1. **The live colour producer is the weak link.** With its production cell
   window it sees only 58/90 frames (30 footprint rejects, 2 no-colour
   rejects); when it does, the corner median is 12.9 px (12.3 mm), the yaw
   median is 7.2 deg and the yaw p95 is 87 deg: the 90 deg axis flips, and it
   can lock onto a wood-grain rectangle away from the tray
   (`overlays/production_00_frame_0008.png`). This is the baseline the servo
   loop actually runs today.
2. **Edge fitting is still the precision source.** `seg-fit` and
   `keypoint-fit` reach 0.62–0.66 px median with 1.5–1.8 px p95; the fit gates
   (edge RMS, inliers) reject the bad frames instead of returning a wrong
   pose.
3. **The 640 full-frame keypoint model is a fast coarse detector, not a pose
   source.** It is 100 % covered and 9 ms, but 4.6 px median (3.8 px even on
   train) and 16 px p95. The error tail is concentrated on frames where a
   corner is under the gripper (`corner_tray_fraction == 0`, correlation with
   the tray-white fraction -0.56). The clean-frame floor is ~2.7 px, so
   resolution/capacity — not only occlusion — limits it.
4. **Upsampling does not rescue it.** Inference at imgsz 960/1280 with the
   image upscaled gave 4.8 and 8.8 px median; the information is not there.
5. **`keypoint-fit` coverage is seed-gated.** The predicted corner yaw is
   often 6–13 deg away from the true edge yaw, so the 6 deg seed bound rejects
   many frames. It does not beat `seg-fit`.

## Second iteration: ROI crops (2026-12-02)

`scripts/build_pose_crops.py` builds a fixed-scale crop dataset (square of
2.5x the tray box, clamped to 96-320 px, shifted inside the frame, resized to
640) and `keypoint-crop` runs a two-stage pass: full-frame model box -> crop
-> crop-trained model. Crop model: YOLO11n-pose, 200 epochs, pose mAP50
0.925. Result: 5.01 px median / 19.35 px p95, i.e. slightly worse than the
full-frame model and twice the time (20.2 ms vs 9.5 ms). On the crop val/test
images the crop model itself is 36.8 / 19.1 crop-pixels off. The pixel-size
hypothesis is refuted: the limit is the faint outer rim plus 68 training
frames, and the crop makes the rim blurrier rather than sharper.

Chessboard negatives: both pose models fire on the three chessboard frames,
but on a translucent rectangular object at the left image border (conf
0.59-0.65), never on the chessboard. Those frames are not clean negatives for
the tray class; a genuinely empty-table frame is needed before claiming the
0 false-positive criterion.

## Decision point

The P1 question "is 640 corner precision enough?" is answered **no**. The
recommended next iteration is a **fixed-scale ROI crop** (tray bbox from the
seg mask, 2–3x upsample) trained and evaluated on the same labels, with
keypoint confidence used to drop occluded corners before PnP (>= 3 visible).
Until that model proves it beats `seg-fit`, `seg-fit` remains the pose source
and the keypoint model is a seed/coarse tracker.

## Limits

* Labels are detector measurements, not human clicks; the `*-fit` rows
  measure agreement with that fit.
* The 49 sweep frames where the whole-table search failed are not scored.
* Timings are laptop RTX 3060, not Orin AGX.
* The manual review pass (10-20 % of frames) has not been done; the review
  sheets and `review.jsonl` are ready in the dataset directory.
