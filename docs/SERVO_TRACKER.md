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

## Offline only

Everything above is offline. No camera, arm, DDS or motion was used, and no
hardware validation is claimed.
