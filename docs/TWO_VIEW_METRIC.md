# Two-view agreement (P3)

The servo fusion blends the top view (colour contour + known-rectangle edge
fit) and the wrist view (depth + plane fit). P3 asks whether the two views
measure the same tray pose within 15 mm at several poses, and whether a
disagreement is rejected loudly instead of silently degrading to top-only.

## Producer side

`scripts/live_fused_target.py --view-log PATH` writes one JSONL record per
frame, before fusion and before the wrist long-axis alignment:

```json
{"stamp_ns": ..., "frame_index": ..., "joints_rad": [...],
 "wrist_depth_scale_m": ...,
 "top":   {"ok": true, "position_m": [...], "yaw_deg": ..., "depth_m": ...,
           "sigma_xy_m": ..., "sigma_yaw_rad": ...},
 "wrist": {"ok": false, "error": "wrist footprint ... outside the window"}}
```

A rejected view keeps the error instead of an empty pose, so the acceptance
rate per pose is measurable. The log is diagnostic only: it does not change
the target, the fusion or the motion path.

## Offline tool

```bash
python3 scripts/eval_two_view.py --log /tmp/servo_views.jsonl \
  --out evidence/two_view_20261203
```

It pairs the per-frame views, reports the disagreement (planar distance, yaw
mod pi, signed dx/dy in the cell frame) overall and per joint pose, and marks
each pose against the P3 15 mm bound. A joint change above 5 deg starts a new
pose group. The fusion gate (30 mm / 15 deg) is reported separately.

## P3 procedure (needs a supervised camera session)

1. Hand-guide the arm to the working pose in teach (the teach-enable frame is
   never sent from software), exit teach, reset the safety latch.
2. Put the tray at 3-5 poses in the cell, one pose at a time; for each pose run
   the producer for 5-10 s with `--view-log` (camera only, no motion).
3. Run `eval_two_view.py` and check every pose: distance median <= 15 mm.
4. If a pose fails, the signed dx/dy shows whether it is a wrist depth scale,
   a chain offset, or an oblique-view bias. Fix the scale/offset, repeat.

## Status (2026-12-03)

Four captures were collected (`evidence/two_view_20261203/`); the arm pose
changed between captures (joint1 18-51 deg, joint6 16 to -75 deg) and the
tray moved. The top-vs-wrist distance medians were 52.2 / 21.1 / 51.3 /
35.8 mm, so the P3 15 mm bound is **not met**. dy was consistently positive
(+16 to +52 mm) and dx changed sign. The 30 mm fusion gate rejected two
captures, passed one at 42 % and passed one at 100 %; that last one would
blend a 21 mm-biased wrist at weight 0.7.

With the per-capture joints, the cell registry and the kinematics, the
simple corrections were fitted over the 119 paired frames: constant offset
residual 23.3 mm, offset + radial depth scale (k = 0.075) 20.2 mm, radial
scale + tool-matrix translation 20.4 mm. The residual stays ~20 mm, so the
error is **not** a depth scale or a constant chain offset; it varies with the
arm pose, pointing to a hand-eye/FK calibration error and/or a view-dependent
wrist plane-fit bias. P3's fix is a proper hand-eye recalibration (known
board, TSAI, several arm poses), not a one-line offset.

**Decision:** moving-target servo stays top-primary (top weight 1.0, wrist
advisory/0) until the wrist is recalibrated and the 15 mm bound is met. The
wrist's own metric is Unverified.
