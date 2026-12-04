# Kinematic calibration (wrist)

After the 2026-12-03 hand-eye attempt showed a pose-dependent ~3 deg FK error,
the wrist view was calibrated as a full kinematic package instead of a single
tool transform.

## Model

`scripts/kinematic_calibrate.py` fits, over fixed-board captures:

* 6 joint zero offsets,
* 5 link-length corrections (base height, upper arm, forearm, wrist offset,
  flange offset),
* the flange->camera transform,
* one fixed board pose in the base frame,

by minimising `T_base_board` disagreement across poses (residual = board pose
difference; scipy `least_squares`, `soft_l1`, weak priors only to pin the
gauge). It reads the `handeye_calibrate.py detect` rows and the runtime
kinematics; leave-one-out reports the held-out prediction error.

## Procedure

1. Fix the 11 x 8 / 17 mm board in the cell (top view confirms it does not
   move).
2. Hand-guide 8-12 poses in the working range (teach; no commanded motion),
   each with the full board and no gripper occlusion.
3. Per pose: `live_fused_target.py --debug-dir --view-log` (last frame),
   then `handeye_calibrate.py detect`.
4. Fit with `kinematic_calibrate.py`; check the after spread and
   leave-one-out. Then hold out a few working-range poses (not in the fit) and
   compare the fitted vs nominal model.

## Result (2026-12-03)

Seven training poses (j2 52-61 deg, j4 ~80-90 deg, j1 -48..37) and three
held-out poses (j2 67-88 deg):

* board spread before **29.8 mm / 3.21 deg**, after **1.75 mm / 0.46 deg**;
* leave-one-out over the seven poses: **max 6.73 mm / 0.74 deg**;
* held-out: **4.5 / 2.4 / 7.0 mm** (fitted) vs **26.0 / 18.6 / 37.1 mm**
  (nominal).

The fitted length corrections are large (-34/-37/-21 mm), which is not
plausible URDF error (the chain was touch-point verified to 0.3 mm). They
behave like a rigid approximation of gravity/deflection, and the absolute
scale is not identifiable from a monocular board with a free board pose. The
package (zeros + lengths + hand-eye + board) must be applied together.

## Applying it

The package is applied in the perception wrist path (PR #66):
`config/wrist_kinematics_piper_x.yaml` + the `wrist_camera_left` matrix;
`live_fused_target.py --wrist-kinematics` uses it for the wrist FK only, and
the system planner keeps the URDF/touch-point chain.

The P3 re-test (2026-12-03, one P3-like pose) still shows **52.6 mm**
top-vs-wrist; the A/B confirms the calibrated chain is active (the wrist
measurement moves by (-40.9, -5.4) mm). The 2026-12-03 wrist audit
(`docs/WRIST_DEPTH_AUDIT.md`) corrects the earlier reading: the wrist **depth
path never ran** in any P3 capture (all 143 records carry the fixed-height
fallback constants `z = 0.017`, `sigma_xy = 0.006`), so the residual is the
monocular pixel-rect fallback under a cropped, oblique view, not a depth/plane
fit and not the camera extrinsic. The P3 bound is not met. Top-primary stands;
the next step is a `--debug-dir` re-capture (the P3 and retest runs saved no
frames) followed by an offline replay.

The older plan (before the application) was:

* the system `configs/robots/piper_x/kinematics.yaml`: joint zeros folded into
  the link rpy and the corrected lengths;
* the perception `config/cell_piper_x.yaml` `wrist_camera_left.matrix`: the
  fitted `T_flange_cam`;
* then repeat the P3 four-capture measurement (top vs wrist) and require
  <= 15 mm.

Until that lands, moving-target servo stays top-primary and the wrist metric
is Unverified. The held-out set covers the j2 axis but keeps j4 near 90 deg;
the P3 j4 58-74 region needs its own held-out poses before a full
working-range claim.
