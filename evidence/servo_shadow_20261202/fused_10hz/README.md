# 2026-12-02 — fused top+wrist shadow at 10 Hz (camera-only)

Status: **hardware session, camera-only, no arm motion commanded**. The arm
was hand-guided in teach mode to a working pose; this is the first fused
(top+wrist) tracker shadow run.

## Setup

* Same Orin session; gateway read-only state; `--tracker shadow`, 10 Hz,
  10 s, `--allow-single-view`.
* Arm hand-guided in teach (the project forbids sending a teach-enable frame
  from software) to `[6.7, 81.2, -52.2, 65.2, 4.5, 4.5] deg`, then teach was
  exited with `0x150 drag_teach=0 + 0x151` and the safety latch reset
  (`I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP`). No motion was commanded.
* Fused targets carried `top_335l 0.30 / wrist_305 0.70`; when the wrist
  footprint was partial the producer fell back to top-only.

## Result (51 sidecar records)

| field | median | p95 | max |
|---|---|---|---|
| sample interval | 100.1 ms | 100.1 ms | 1.101 s |
| shadow prediction error (settled) | 0.0036 mm | 0.0162 mm | 0.0520 mm |
| estimated speed (settled) | 14.7 mm/s | 66.8 mm/s | 106.4 mm/s |
| fused position x | 0.2125 m | 0.2148 m | 0.2152 m |
| fused position y | 0.1207 m | 0.1227 m | 0.1275 m |
| fused yaw | -0.92 deg | 0.65 deg | 4.15 deg |

* 40/51 measured, 11 coasted (fusion rejected: views disagreed or the wrist
  footprint was partial), 48/51 valid.
* The first 3 measured frames locked onto a different bright object at
  x = 0.37 m / yaw ~60 deg before the wrist prior settled; from frame 4 the
  fused target is the tray at (0.213, 0.121 m) and stays within 3 mm.
* The settled subset (36 frames) prediction error is 3.6 um median /
  52 um max at 100 ms.

## Limits

* Static tray; no moving target in this run.
* The hand-guided pose is not the exact calibrated servo pose (j2 81 deg vs
  105, j3 -52 vs -80); the wrist view had partial-footprint rejections.
* 3 initial wrong-object frames: the top-only fallback can lock onto another
  bright rectangle when the wrist view fails; a real run should enable the
  producer's target-jump gate or seed the prior before the first frame.
* No arm motion was commanded; the teach hand-guide is an operator action.
