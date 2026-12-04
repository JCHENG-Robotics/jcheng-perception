# Servo pose tracker

`jcheng_perception_core/servo_tracker.py` is a timestamped constant-velocity
Kalman filter over the tray pose `[x, y, yaw, vx, vy, omega]` in the cell
frame. It is ROS-free and has no I/O, so the live producer, the offline bench
and the future domain-42 node all feed the same class.

## Behaviour

* **Yaw is a rectangle angle (mod pi).** A measurement is aligned to the
  branch nearest the prediction, so a wrap from +179 deg to -179 deg is a
  2 deg change.
* **Prediction is speed-gated.** `predict(stamp, hold_below_mps=...)` holds
  the last filtered pose when the estimated speed is below the gate; below
  the gate, extrapolating `v * dt` only adds noise.
* **Missed measurements hold, they do not extrapolate.** A hand-moved target
  that stops right after a move is the common case; extrapolating it
  overshoots. `eval_tracker.py --coast-hold` (default) uses hold across
  missed frames.
* **Age is explicit.** `source_age_s` and `valid` are returned; the control
  loop decides. The sweep shows a one-frame hold (<= 250 ms) is
  control-grade (1.3 mm median) while holding 0.5-0.75 s reaches 84 mm.

## Latency work (2026-12-02)

The seg+fit pipeline cost 30.6 ms on the laptop RTX 3060; the profile was
2.4 ms undistort, 10.3 ms YOLO segmentation, 0.7 ms plane seed, and **17.4 ms
known-rectangle edge fit**. The edge fit was dominated by a Python loop of
~4,200 scalar bilinear samples. `_bilinear_grid` vectorises the same
four-pixel blend; `_sample_edge` now returns bit-identical pixels/gradients
(equivalence tests in `tests/test_known_rectangle.py`) in **2.5 ms**.

Pipeline-only totals (image decode excluded): seg-fit is now **16.1 ms** at
imgsz 640, 15.9 ms at 480 and 384. A 20 Hz tick (50 ms) has room for the
measurement plus prediction; a 10 Hz tick has plenty.

Segmentation inference size: 480 keeps the same coverage (61/81) and median
centre error (0.59 mm vs 0.86 mm) as 640; 384 loses eight frames. The
inference itself is only ~10 ms, so lowering imgsz buys almost nothing — the
edge fit was the cost. Keep 640 as the trained resolution.

## Tracker results (4 fps sweep, 81 labels, 250 ms)

| arm | coverage | error median | error p95 |
|---|---|---|---|
| seg-fit measurement | 61/81 | 0.86 mm | 2.20 mm |
| tracker, measured frames | 61/81 | 0.98 mm | 5.96 mm |
| tracker, coasted frames | 14/81 | 2.84 mm | 83.47 mm |
| zero-order hold | 81/81 | 0.95 mm | 18.32 mm |

Coasting raises valid targets from 61 to **75/81**. Split by age, the coasted
hold is 1.31 mm median (max 10 mm) at <= 250 ms, 6.99 mm (max 83 mm) at
500 ms and 5.41 mm (max 84 mm) at 750 ms. The control loop should therefore
require `source_age_s <= 0.25`; longer holds are a monitoring fallback, not a
servo target.

## Prediction

At 250/500 ms on the sweep the predictor is **not better than holding**
(1.49 vs 1.04 mm, 1.51 vs 0.93 mm; p95 30-57 vs 7-23 mm): the hand motion is
start-stop, not constant velocity. The synthetic 10 Hz constant-velocity test
is the positive case — 0.2 mm vs 10 mm error at 100 ms — so velocity
prediction belongs to the 10-20 Hz control tick (50-100 ms), not to
recovering a lost frame.

## Shadow mode

`scripts/live_fused_target.py --tracker shadow` runs the same `ShadowTracker`
beside the live fused stream and writes a sidecar JSONL
(`<out>.tracker.jsonl`, or `--tracker-log`). Each accepted target records the
prediction made from the previous state *before* the update
(`prediction_mm`, `prediction_yaw_deg`), the filtered pose/velocity, the
source age and the coast/valid flags; rejected frames record
`measured=false` with a reason. The published `servo_target.v1` file is
unchanged: shadow mode cannot move the arm.

`eval_tracker.py` uses the same class for its offline replay, so
`evidence/servo_tracker_20261202/stream.jsonl` is the sidecar format the live
run will produce.

### Hardware shadow run (2026-12-02)

The first camera-only run on the Orin (`evidence/servo_shadow_20261202/`, 25
targets, 5 Hz, top view only) exercised the whole path against the real
sensors and the gateway state. 25/25 targets were measured and valid, none
coasted. The tray was static: the shadow prediction error was 1 um median /
6.2 um max at 200 ms, while the estimated speed was 6.7 mm/s median and
21 mm/s max - measurement noise at/above the 0.015 m/s gate, which is exactly
why the gate exists. The arm is parked at its zero pose, so the wrist view
was rejected (1.9-2.9 m footprint) and the run used `--view top
--allow-single-view`; no arm motion was performed.

A second run at 10 Hz (30 s) caught a hand-moved tray: speed 69.6 mm/s
median / 144 p95 / 236 max, and the shadow prediction error at 100 ms was
**0.015 mm median / 0.031 p95 / 0.064 max**. A zero-order hold at 70 mm/s
over 100 ms is ~7 mm, so the predictor removes the 100 ms lag by more than
two orders of magnitude on this stream. 290/294 frames were measured; the 4
misses were coasted and bridged, and all 294 were valid. This is consistency
against the next measurement, not an independent pose-accuracy claim, and no
in-motion frame was saved (the next moving run adds `--debug-dir`).

The fused top+wrist path was exercised the same day after a hand-guided
teach pose (no commanded motion): 40 measured targets at 10 Hz with
`top_335l 0.30 / wrist_305 0.70`, settled pose (0.2125, 0.1207 m) / -0.92 deg,
and a shadow prediction error of 3.6 um median / 52 um max at 100 ms. Eleven
frames were fusion-rejected and coasted; the first three frames locked onto a
different bright object before the wrist prior settled, so a real run should
gate target jumps. See `evidence/servo_shadow_20261202/fused_10hz/`.

## Offline only

Everything above is offline. No camera, arm, DDS or motion was used, and no
hardware validation is claimed.
