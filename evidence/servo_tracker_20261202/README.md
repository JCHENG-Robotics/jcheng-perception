# 2026-12-02 — servo tracker and seg+fit latency (P2-1)

Status: offline only. No camera, arm, DDS or motion; no hardware validation is
claimed. This is the first P2 slice, after the P1 conclusion that corner
regression is a coarse source and the pose comes from the seg mask + known-
rectangle edge fit.

## What was built

* `jcheng_perception_core/servo_tracker.py` — timestamped constant-velocity
  Kalman filter `[x, y, yaw, vx, vy, omega]`, yaw handled mod pi, speed-gated
  prediction, bounded coast/lost, explicit `source_age_s`.
* `scripts/eval_tracker.py` — runs seg-fit over the 4 fps sweep, sweeps the
  segmentation inference size, and scores the tracker, coasting and the
  250/500 ms prediction horizon against the labels.
* `known_rectangle._sample_edge` vectorised (`_bilinear_grid`), with
  equivalence tests against the old loop.

## Results

Segmentation sizes (81 sweep labels, pipeline timing excludes image decode):

| seg imgsz | ok | centre med mm | centre p95 mm | time p50 ms |
|---|---|---|---|---|
| 640 | 61/81 | 0.86 | 2.20 | 16.1 |
| 480 | 61/81 | 0.59 | 2.44 | 15.9 |
| 384 | 53/81 | 0.68 | 1.94 | 15.9 |

Tracker (imgsz 640, coast 0.30 s, lost 0.80 s, hold below 0.015 m/s):

| arm | frames | error med mm | error p95 mm |
|---|---|---|---|
| measured | 61 | 0.98 | 5.96 |
| coasted | 14 | 2.84 | 83.47 |
| zero-order hold | 81 | 0.95 | 18.32 |

Valid targets 75/81 (93 %) vs 61/81 (75 %) measurement coverage.

Coasted error by age: <= 250 ms 1.31 mm median / 10 mm max (7 frames);
500 ms 6.99 mm / 83 mm (3); 750 ms 5.41 mm / 84 mm (4).

Prediction: 250 ms 1.49 mm vs hold 1.04 mm; 500 ms 1.51 vs 0.93 mm. On this
sweep the predictor does not beat holding because the hand motion is
start-stop. The 10 Hz constant-velocity unit test is the positive case
(0.2 mm vs 10 mm at 100 ms).

## Latency

Profile before: 2.4 ms undistort, 10.3 ms YOLO seg, 0.7 ms seed, **17.4 ms
edge fit** = 30.6 ms. The edge fit was ~4,200 scalar bilinear calls per frame.
The vectorised sampler is bit-identical (equivalence tests) and takes 2.5 ms;
seg-fit is **16.1 ms**. That makes the 20 Hz budget (50 ms) realistic for the
measurement path.

## Decisions

1. **Hold across missed measurements; never extrapolate a lost frame.** On the
   coasted frames the hold is 1.28 mm median; extrapolation was 13.1 mm and
   reached 71 mm where the hand stopped.
2. **Gate on age.** Use the tracker only while `source_age_s <= 0.25` for a
   control target; longer holds are a monitoring fallback.
3. **Predict only at short horizons.** Velocity prediction is for the 50-100
   ms control tick, not for bridging 250+ ms gaps.
4. **Keep imgsz 640 for the seg model.** 480 is not worse but not faster;
   384 loses coverage. The edge fit, not the detector, was the cost.

## Limits

* The sweep is 4 fps and quasi-static between many frames; it cannot measure
  10-20 Hz prediction quality. The 10 Hz positive case is synthetic.
* Timings are the laptop RTX 3060, not the Orin AGX.
* Coasted p95 (83 mm) is driven by 0.5-0.75 s holds; it is why the age gate is
  required.
