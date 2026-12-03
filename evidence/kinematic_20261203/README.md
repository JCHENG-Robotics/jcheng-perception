# 2026-12-03 — wrist kinematic calibration (joint zeros + link lengths)

Status: **hardware session, camera-only, no commanded motion**. Seven
training poses and three held-out working-range poses on a fixed board. The
fitted model predicts the held-out poses to **7 mm**, versus 19-37 mm for the
nominal model.

## Setup

* Orin, board 11 x 8 / 17 mm fixed in the cell (the top view confirms it did
  not move). Arm hand-guided in teach; no motion commanded.
* Per pose: `live_fused_target.py --debug-dir --view-log` (last frame after
  auto-exposure), `handeye_calibrate.py detect` board PnP. Training reproj
  0.058-0.092 px; held-out 0.063-0.079 px.
* Fit: 6 joint zeros + 5 link-length corrections + the flange->camera
  transform + one fixed board pose (23 parameters), scipy least squares with
  weak gauge priors.

## Training poses and fit

| pose | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 |
|---|---|---|---|---|---|---|
| 1 | 1.2 | 51.9 | -69.0 | 80.4 | 3.0 | 2.8 |
| 2 | 15.4 | 58.6 | -94.9 | 90.4 | 17.3 | -13.5 |
| 3 | -7.7 | 56.7 | -91.7 | 90.4 | -2.9 | 70.1 |
| 4 | -12.2 | 60.9 | -115.6 | 90.3 | 8.1 | 77.0 |
| 5 | -2.7 | 59.5 | -108.2 | 89.9 | 1.6 | 0.0 |
| 6 | 36.5 | 52.3 | -88.4 | 89.5 | 28.5 | 69.6 |
| 7 | -48.2 | 52.8 | -86.3 | 89.3 | -25.3 | -58.5 |

* Board spread before (nominal model): **29.8 mm / 3.21 deg**.
* Board spread after: **1.75 mm / 0.46 deg**.
* Leave-one-out over the 7 poses: **max 6.73 mm / 0.74 deg**.
* Fitted joint zeros (deg): `[0.0, 0.56, 0.90, -0.55, -2.88, 1.22]`.
* Fitted length corrections (mm, base z / a2 / a3 / a4 / d5):
  `[0.0, -33.7, -36.6, -21.0, -0.8]`.

## Held-out working-range validation

Three poses in the P3 joint region (j2 67-88 deg), not used in the fit:

| held-out pose | j2 deg | j4 deg | fitted model error | nominal model error |
|---|---|---|---|---|
| 1 | 76.1 | 89.5 | 4.5 mm / 0.66 deg | 26.0 mm / 1.15 deg |
| 2 | 67.2 | 89.8 | 2.4 mm / 0.14 deg | 18.6 mm / 0.96 deg |
| 3 | 87.7 | 89.5 | 7.0 mm / 0.84 deg | 37.1 mm / 1.08 deg |

The fitted model stays under the P3 15 mm bound on all three; the nominal
model fails by 2-3x.

## Interpretation

* The kinematic package (zeros + lengths + hand-eye + board) explains the
  pose-dependent wrist error. The large length corrections (-34/-37/-21 mm)
  are **not** plausible URDF errors (the chain was verified to 0.3 mm at the
  touch points); they behave like a rigid approximation of gravity/deflection
  over the working range. The absolute scale is not identifiable from a
  monocular board with a free board pose, so the package must be applied
  together, not as individual "true" lengths.
* The held-out validation covers the j2 axis of the working range (67-88 deg)
  but keeps j4 near 90 deg; the P3 poses also used j4 58-74, which is not
  covered here. More poses with j4 variation would be needed before claiming
  the full working range.

## Not applied yet

The fitted package is not in the runtime config. Applying it means:

* the system `configs/robots/piper_x/kinematics.yaml` (zeros folded into the
  link rpy, corrected lengths), and
* the perception `config/cell_piper_x.yaml` `wrist_camera_left.matrix`
  (fitted `T_flange_cam`),

followed by the P3 four-capture re-test (top vs wrist) to confirm <= 15 mm.
Until then, moving-target servo stays top-primary and the wrist metric is
Unverified.

## Limits

* 7 training + 3 held-out poses, one board position, j2 52-88 deg, j4 ~90 deg.
* No motion was commanded; teach is an operator action.
