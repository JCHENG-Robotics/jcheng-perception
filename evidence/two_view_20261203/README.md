# 2026-12-03 — two-view agreement at four captures (P3)

Status: **hardware session, camera-only, no commanded motion**. Four
captures, each with its own arm pose and tray pose (the operator moved the
arm between captures while placing the tray). The P3 bound (<= 15 mm per
pose) is **not met**.

## Setup

* Orin, gateway read-only state. The arm was hand-guided in teach (software
  never sends the teach-enable frame), then teach was exited with
  `0x150 drag_teach=0 + 0x151` and the safety latch reset before capture 1.
  No arm motion was commanded.
* Per capture: a 6 s `live_fused_target.py --view-log` run at 5 Hz (capture 1
  used `--allow-single-view`; captures 2-4 required both views). The logs are
  `poseN.jsonl`; the per-pose metrics/report are in `poseN/`.
* The top view is the reference (known-rectangle edge fit); the wrist is the
  depth/plane fit.

### Arm pose per capture (measured joints, deg)

| capture | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 |
|---|---|---|---|---|---|---|
| 1 | 18.2 | 81.8 | -50.9 | 57.9 | 4.0 | 16.0 |
| 2 | 34.0 | 92.6 | -60.2 | 61.6 | 1.9 | 31.4 |
| 3 | 50.7 | 75.2 | -53.5 | 74.1 | 6.0 | 51.2 |
| 4 | 15.2 | 75.2 | -56.7 | 70.7 | -1.1 | -74.9 |

## Result

| capture | frames | both ok | distance med mm | distance p95 mm | dx med mm | dy med mm | within 30/15 gate |
|---|---|---|---|---|---|---|---|
| 1 | 54 | 51 | 52.2 | 63.9 | -2.4 | +52.1 | 0% |
| 2 | 25 | 20 | 21.1 | 24.4 | -13.3 | +16.4 | 100% |
| 3 | 27 | 24 | 51.3 | 52.3 | -29.8 | +41.7 | 0% |
| 4 | 27 | 24 | 35.8 | 46.9 | +17.1 | +31.3 | 42% |

## Findings

1. **Every capture exceeds the 15 mm P3 bound** (21-52 mm median). The wrist
   measurement is not within the metric the fused servo target needs.
2. **dy is consistently positive** (+16 to +52 mm): the wrist reads the tray
   farther in cell +y than the top. dx changes sign (-30 to +17 mm).
3. **The fusion gate is doing what it was built to do, but its bound is too
   loose for the servo.** Captures 1 and 3 are rejected (0% within 30 mm);
   capture 4 passes only 42%; capture 2 passes 100% and would blend a
   21 mm-biased wrist at weight 0.7, corrupting the fused target by ~15 mm.
4. **No simple correction model explains the disagreement.** Using the
   per-capture firmware joints, the cell registry and the PiPER kinematics to
   place the wrist camera in the cell frame, and fitting
   `wrist - top = offset + k * (top - camera)` over the 119 paired frames:

   | model | residual median | residual p95 |
   |---|---|---|
   | constant offset only | 23.3 mm | 31.9 mm |
   | offset + radial depth scale (k = 0.075) | 20.2 mm | 30.3 mm |
   | radial scale + tool-matrix translation | 20.4 mm | 65.4 mm |

   The residual stays ~20 mm, i.e. of the same order as the disagreement. The
   error varies with the arm pose, which points to a **hand-eye / FK
   calibration error and/or a view-dependent wrist plane-fit bias**, not a
   depth scale or a constant chain offset. P3's fix is therefore a proper
   hand-eye recalibration (known board, TSAI, several arm poses), not a
   one-line offset.
5. This matches the roadmap decision point: until the wrist metric is fixed,
   moving-target servo stays **top-primary** (top weight 1.0, wrist
   advisory/0), not 0.30/0.70.

## Limits

* Four captures; the arm pose changed between captures, so the data mixes
  arm-pose and tray-pose effects (which is how the pose dependence was seen).
* The top is the reference; its own edge-fit error (~1 mm) is small relative
  to the 21-52 mm disagreement.
* No correction was applied; the numbers above are the input for a hand-eye
  recalibration session.
* No arm motion, no ExecuteMotion, no motion lease.
