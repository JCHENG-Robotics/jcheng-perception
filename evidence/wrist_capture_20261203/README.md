# 2026-12-03 — wrist re-capture (depth path audit follow-up)

> Evidence class: **hardware session (camera only; the arm was moved by an
> authorized JOINT_TRAJECTORY helper, no hand-guiding)**. Verification:
> **Unverified / NOT met** — the two-view 15 mm bound is still missed, and the
> re-capture shows the residual is **larger**, with the depth path active.
> This is a negative result; it does not support the depth-fit hypothesis.

## Setup

* Orin, plain gateway (no in-process stream), arm moved by
  `deploy/piper-cell/wrist_pose_move.py` (two-point JOINT_TRAJECTORY,
  16 s moves, the 0.5 deg/tick deviation window required the slow rate).
* Producer `live_fused_target.py` at 5 Hz for 4 s per pose, `--debug-dir` +
  `--view-log` (colour + Y16 depth + joints saved), preview service stopped /
  handed off via the owner file.
* Poses (commanded, measured to 0.1 deg):
  * A `[18, 82, -51, 58, 4, 16]` — captured before a USB controller failure
    and lost with the /tmp reboot; not part of this dataset.
  * B `[40, 78, -62, 64, 5, -15]` — arm high, wrist ~31 cm above the tray.
  * C `[-8, 86, -54, 60, 2, 35]` — wrist 15-17 cm above the tray.

## Result (B and C, 13 both-view frames each)

| pose | wrist path | frames | wrist z | sigma_xy | dx / dy med | 3D distance med |
|---|---|---|---|---|---|---|
| B | **fallback** (fixed 17 mm) | 13 | 0.0170 | 0.0060 | +58.2 / −10.7 mm | **59.1 mm** |
| C | **depth path active** | 7 | 0.0122–0.0170 | 0.0022 | +28.0 / −63.2 mm | **68.9 mm** |
| C | fallback (other frames) | 6 | 0.0170 | 0.0060 | +29.5 / −73.4 mm | 78.2 mm |

The depth-path fixes from PR #71 work: pose C frames carry
`sigma_xy = 0.0022` (not the 0.006 fallback constant) and a measured z of
12.2 mm, so the new sampling/de-projection is actually used. But the
wrist-to-top distance is **69 mm with the depth path**, larger than the
52.6 mm the old fallback produced, and the residual direction (dy −63..−73 mm
at pose C, dx +58 mm at pose B) **changes with the pose**.

## Interpretation

* The depth/plane fit is **not** the dominant residual: when it engages it
  does not reduce the disagreement.
* The residual varies with the pose (dy sign/size flips between B and C),
  which is the signature of a **kinematic-model gap in the j4 58–74 deg /
  j2 78–86 region**: the 2026-12-03 kinematic calibration was fitted and
  held out at j4 ~90 deg (the workspace 67–88 deg), and the P3 j4 58–74
  band was explicitly not covered (`docs/KINEMATIC_CALIBRATION.md`).
* A lateral (dy) offset cannot be fixed by a better tray plane fit; it needs
  the model (joint zeros / link lengths / hand-eye) re-fitted with poses in
  this j4 band, or the wrist stays advisory-only (top-primary).

## Next

1. Extend the kinematic calibration with 5–8 poses in the P3 band
   (j4 55–75 deg, j2 75–90) using the board; re-check the held-out.
2. Repeat this three-pose two-view capture with the re-fitted model and the
   depth path; require <= 15 mm before the wrist is fused with weight.
3. Until then: top-primary (wrist weight 0), the fusion gate's 30 mm/15 deg
   rejection stays.

## Files

* `pose2_view_log.jsonl` / `pose3_view_log.jsonl` — per-frame top/wrist
  observations (cell-frame pose, yaw, depth, sigma) from the producer.
* `pose*_top_0017.png`, `pose*_wrist_0017.png`, `pose*_wrist_depth_0017.npy`
  — the last frame of each pose (colour + raw Y16 depth) for offline replay.
