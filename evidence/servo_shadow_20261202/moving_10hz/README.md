# 2026-12-02 — moving-target shadow at 10 Hz (camera-only)

Status: **hardware session, camera-only, no arm motion**. A person at the
table hand-moved/rotated the tray during a 30 s top-only run; this is the
first real moving-target data for the tracker.

## Setup

Same Orin session as the static run: gateway state read-only, top camera
(335L) only (`--view top --allow-single-view`), `--tracker shadow
--tracker-log`, `--rate-hz 10 --duration-s 30`. No arm motion, no
ExecuteMotion, no lease.

The stream started with the tray already away from its rest pose
(0.352, -0.017 m / -66.9 deg), oscillated around (0.346, -0.004 m) with the
yaw around -56 deg for ~29 s, and the tray was back at its rest pose
(0.229, 0.126 m / -1.2 deg) two minutes later.

## Result (294 sidecar records)

| field | median | p95 | max |
|---|---|---|---|
| sample interval | 100.1 ms | 100.1 ms | 400.5 ms |
| estimated speed | 69.6 mm/s | 144.0 mm/s | 236.2 mm/s |
| shadow prediction error (all) | 0.015 mm | 0.031 mm | 0.064 mm |
| shadow prediction error (speed > 20 mm/s, 272 frames) | 0.016 mm | 0.031 mm | 0.064 mm |
| shadow prediction error (static subset, 17 frames) | 0.008 mm | 0.016 mm | 0.017 mm |

* 290/294 frames measured, 4 coasted (`no target`), **294/294 valid**; the
  tracker bridged every miss (ages 0.1-0.3 s).
* Consecutive measured positions move 8.6 mm median per 100 ms, consistent
  with the reported speed; the trajectory is smooth, not a two-cluster
  flicker.
* At 100 ms and ~70 mm/s, a zero-order hold would be ~7 mm off; the shadow
  prediction is 15 um, i.e. the predictor removes the 100 ms lag by more than
  two orders of magnitude on this stream.

## Limits

* No in-motion frame was saved (the run omitted `--debug-dir`). Object
  identity during the motion is inferred from the smooth trajectory, the
  colour-only top observation and the return to the tray rest pose; the next
  moving run must save frames.
* Top-only; the fused wrist view was not exercised (the arm is parked at
  zero).
* The reference is the next measurement, not an independent ground truth;
  this measures tracker consistency, not absolute pose accuracy.
* One 30 s run at ~9.7 Hz.
