# 2026-12-03 — two-view agreement at four tray poses (P3)

Status: **hardware session, camera-only, no commanded motion**. One
hand-guided arm pose, four operator-placed tray poses. The P3 bound
(<= 15 mm per pose) is **not met**.

## Setup

* Orin, gateway read-only state; arm hand-guided in teach to
  `[18.2, 81.8, -50.9, 57.9, 4.0, 16.0] deg` (software never sends the
  teach-enable frame), then teach exited with `0x150 drag_teach=0 + 0x151`
  and the safety latch reset. No arm motion was commanded.
* For each tray pose: a 6 s `live_fused_target.py --view-log` run at 5 Hz
  (pose 1 used `--allow-single-view`; poses 2-4 required both views). The
  logs are `poseN.jsonl`; the per-pose metrics/report are in `poseN/`.
* The top view is the reference (known-rectangle edge fit); the wrist is the
  depth/plane fit.

## Result

| pose | frames | both ok | distance med mm | distance p95 mm | dx med mm | dy med mm | within 30/15 gate |
|---|---|---|---|---|---|---|---|
| 1 | 54 | 51 | 52.2 | 63.9 | -2.4 | +52.1 | 0% |
| 2 | 25 | 20 | 21.1 | 24.4 | -13.3 | +16.4 | 100% |
| 3 | 27 | 24 | 51.3 | 52.3 | -29.8 | +41.7 | 0% |
| 4 | 27 | 24 | 35.8 | 46.9 | +17.1 | +31.3 | 42% |

## Findings

1. **Every pose exceeds the 15 mm P3 bound** (21-52 mm median). The wrist
   measurement is not within the metric the fused servo target needs.
2. **dy is consistently positive** (+16 to +52 mm): the wrist reads the tray
   farther in cell +y than the top. dx changes sign (-30 to +17 mm), so this
   is not a single translation: a chain/hand-eye offset plus a pose- or
   view-dependent component (depth scale / plane fit) fits the data better.
3. **The fusion gate is doing what it was built to do, but its bound is too
   loose for the servo.** Poses 1 and 3 are rejected (0% within 30 mm); pose 4
   passes only 42%; pose 2 passes 100% and would blend a 21 mm-biased wrist at
   weight 0.7, corrupting the fused target by ~15 mm.
4. This matches the roadmap decision point: until the wrist metric is fixed,
   moving-target servo should be **top-primary** (top weight 1.0, wrist
   advisory/0), not 0.30/0.70.

## Limits

* One arm pose and four tray poses; not a full pose sweep of the arm.
* The top is the reference; its own edge-fit error (~1 mm) is small relative
  to the 21-52 mm disagreement.
* No depth-scale/offset correction was attempted in this run; the signed
  dx/dy table is the input for that correction.
* No arm motion, no ExecuteMotion, no lease for motion.
