# Dual-camera servo target (top 335L + wrist 305)

The system `SERVO` dry-run needs one cell-frame target per tick. This page
records the Phase 1 dual-camera producer: the top Gemini 335L is the coarse
external view, the left wrist Gemini 305 is the fine view with registered
depth, and the two `TargetObservation`s are combined with the existing
distance/role weighted `fuse_observations`.

Status: **Partially verified**. The fused math and the top/wrist target
geometry pass synthetic tests; the live wrist depth scale is **Unverified** and
the top/wrist absolute chains differ by (28, 11, 41) mm at the 2026-11-30 board.
The fusion is a local correction, not a metrology claim. No arm motion is
involved.

## Cameras

| View | Model / serial | Frame | Intrinsics | Pose |
|---|---|---|---|---|
| Top | Gemini 335L `CP2C8630023G` | `camera_color_optical_frame` | `evidence/calibration_20261130_cell_frame/top_intrinsics_result.json` | static `cell -> camera` edge in `config/cell_piper_x.yaml` |
| Wrist | Gemini 305 `CV2F861000LH` | `wrist_camera_color_optical_frame` | same evidence bundle, wrist file | live `T_cell_base @ FK(base -> flange) @ T_flange_cam`; hand-eye `Partially verified` |

Both cameras are opened by serial through the Orbbec SDK; do not use a V4L2
`/dev/video*` node on the two-camera host.

## Configs

- `config/servo_fusion.yaml`: a `cameras` mapping (top external, wrist wrist)
  plus the `FusionConfig` keys. `load_camera_specs` and `load_fusion_config`
  read the same file. `target_frame: cell`; the FINE phase prior favours the
  wrist, COARSE favours the top.
- `config/cell_piper_x_wrist_depth.yaml`: the wrist depth source profile
  (`D2C_SW`, Y16, 640x480, serial `CV2F861000LH`). The raw depth scale is
  **Unverified**; check it against the cell plane/board before treating the
  fused position as metric.

## Method

1. Top: undistort, mask the bluish-white tray, take the min-area rectangle,
   back-project its corners at the tray-top height (`--height-m`, default
   17 mm) through the static cell homography. Position is coarse; yaw from the
   pixel rectangle is coarse (the synthetic test shows several degrees).
2. Wrist: mask the tray, take the min-area rectangle, sample the registered
   depth at the four corners, back-project each corner into the wrist camera,
   transform to cell with the live `T_cell_cam`, and fit the centre/yaw. If
   fewer than three corners have depth, fall back to the cell-plane homography
   and widen the covariance / lower the detection score. The yaw is voted
   from the straight visible edges on the cell plane: the image-border run is
   excluded, the 90 deg ambiguity is resolved by the known 86 mm width, and
   the top view's yaw is used as a hint when both views are fused. A visible
   band shorter than the width (a cropped close view) therefore keeps the
   long axis instead of flipping by 90 deg.
3. Both producers return a `TargetObservation` in the cell frame with a
   diagonal covariance (top ~4 mm xy / 5 mm z; wrist depth-model sigma).
4. `fuse_observations([top, wrist], Phase.FINE, specs, fusion)` returns the
   weighted position/covariance and the highest-weight yaw. The output is a
   `jcheng.perception.servo_target.v1` payload: `position`, `yaw_deg`,
   `covariance`, `confidence`, `weights`, `sources`, `depths`, `stamp_ns`,
   per-view observations and provenance.

## Live use (Orin, camera only)

```bash
~/venvs/orbbec/bin/python scripts/live_fused_target.py \
  --state-json /tmp/measured_state.json \
  --out /tmp/servo_target.json --duration-s 15 --rate-hz 10
```

- `--state-json` is a recorded `joint_names` + `positions` snapshot
  (stationary arm). With `--gateway` + `--token-file` the measured state is
  re-read every `--state-every` frames (default 1), so the eye-in-hand wrist
  pose follows a moving arm; a `fresh: false` state is rejected. The script
  never calls a motion route.
- Both views are required by default; `--allow-single-view` is a debug
  fallback and is recorded in the target provenance.
- The target is written atomically to `--out`; the system
  `deploy/piper-cell/servo_mve.py` consumes it in dry-run.

## Live bring-up 2026-12-02

First attempt: both cameras opened and the script wrote 32 targets; the top
view produced `(0.3275, 0.0164, 0.017)` m, yaw `25.1 deg`, while the wrist view
fail-closed (dark frame, gripper jaws in the foreground, tray not in view at
the teach pose). The tray in the top image was **leaning**, not flat, so the
top target is not a valid pick pose.

Second attempt after the operator placed the tray flat and moved the arm to an
in-envelope teach pose: the top-only target is `(0.3061, 0.2543, 0.017)` m,
yaw `-16.07 deg`; the wrist-only target is `(0.2704, 0.0086, 0.0614)` m, yaw
`-15.08 deg` (the wrist sees the near fixture, not the far tray). The new
cross-view consistency gate rejects the pair (about 0.25 m disagreement), so
the dual-camera path is still not achieved. The follow-up also uses the SDK's
reported **0.1 mm** wrist depth unit and a candidate selection that ignores a
larger keyboard-like blob.

Precondition for the next run: the tray flat, and the wrist camera over the
same tray with the jaws not occluding it. Evidence:
[`evidence/servo_fusion_20261202/`](../evidence/servo_fusion_20261202/README.md).

## Live two-view loop 2026-12-02

After the wrist long-axis vote and the live extrinsic landed, one supervised
two-view SERVO session (operator authorization, clear cell) ran the system
client at 5 Hz against this producer. Result: **100/100 setpoints COMPLETED**,
tick interval median **0.1998 s (5.0 Hz)**, safety `MOTION_ACTIVE` throughout,
final settled error **0.84 mm / 0.16 deg**, clean software stop; final joints
`j1 -0.0120, j2 1.8291, j3 -1.4031, j4 1.2310, j5 0, j6 0.0357` rad. The
producer wrote both-view targets (weights top 0.30 / wrist 0.70) during the
session; a 12 s camera-only check accepted 47/50 frames, and a 5 s window
measured 25 targets (5 Hz). The producer's average update rate under the
client was lower (periodic camera stalls); the client held the last target
between updates. Session evidence is in
`servo_session/evidence_20261202/two_view_5hz/` in the workspace (client log,
JSONL, producer log, final state/safety).

A second session with a 6 Hz producer target and no separate `/v1/safety`
poll reached 65 COMPLETED setpoints, then the gateway rejected one setpoint
with `STEP_LIMIT 0.052 > 0.050 rad` and the client stopped cleanly. Use
`--max-joint-step-deg 1.8` (not 2.0) to keep a margin over the 0.05 rad
gateway limit when the measured state trails the command.

## Limits / next

- Wrist depth scale and the top/wrist absolute chain gap are unverified; the
  fused target is for the local servo correction, not a metric measurement.
- The top yaw is coarse by construction; the FINE fusion weights favour the
  wrist, but the dry-run must still check the target yaw against the slot/tray
  labels.
- The live loop now follows a moving arm by re-reading the measured joints
  every frame. The state is read after the colour frames arrive, not
  interpolated to the exposure stamp, so a fast move leaves a small
  (sub-tick) extrinsic lag.
- Position still comes from the four min-area-rect corners; a cropped view
  biases it towards the visible band even though the yaw vote recovers the
  axis. The top/wrist cross-view gate and the fused weighting bound that.
- No hardware servo is claimed by this repository; the system Phase 1 is
  dry-run only.
