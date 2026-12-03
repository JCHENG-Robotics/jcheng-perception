# 2026-12-03 — j4 extension of the wrist kinematic package

Status: **two hardware sessions, commanded motion (operator-authorized)**. Round
one added six poses at j4 65-89 deg to the seven 2026-12-03 poses; round two
moved the board further from the base and added three poses at j4 57-62 deg so
the P3 band is measured instead of extrapolated. All sixteen poses refit the
same 23-parameter package (6 joint zeros, 5 link-length corrections,
flange->camera, one board pose).

## Why

The first package covered j2 52-88 deg with j4 near 90 deg. The P3 working
poses use j4 58-74, and the tray re-test residual stayed 52-69 mm and
pose-dependent, so the model gap was attributed to that band.

## Setup

* Orin, board 11 x 8 / 17 mm fixed in the cell; the whole board unoccluded in
  the wrist view at the reference pose `[-0.7, 76.4, -102.9, 89.5, 3.5, 2.7]`.
* Camera: the perception producer is the only process that opens the cameras;
  it publishes `/dev/shm/jcheng-preview/wrist.jpg` copies at 3 Hz and this
  session's capture reads only those copies (`capture_wrist.py --source tap`).
* Per pose: JOINT_TRAJECTORY 20 s (`wrist_pose_move.py`), then 8 wrist frames
  after a 3-frame warm-up, board PnP per frame, best reprojection kept.
* The safety stop latch re-armed between moves and was cleared per pose with
  the documented `I_HAVE_VERIFIED_THE_BUS_AND_CLEARED_THE_STOP` phrase after
  the measured state was confirmed fresh and bus-verified.

## Poses and detection

| index | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 | reproj px |
|---|---|---|---|---|---|---|---|
| 1 | 0.0 | 76.1 | -102.9 | 85.1 | 3.5 | 3.0 | 0.061 |
| 2 | 0.0 | 76.1 | -102.9 | 80.1 | 3.5 | 3.0 | 0.080 |
| 3 | 0.0 | 76.1 | -102.9 | 75.0 | 3.5 | 3.0 | 0.084 |
| 4 | 0.0 | 76.1 | -102.9 | 70.0 | 3.5 | 3.0 | 0.086 |
| 5 | 0.0 | 76.1 | -102.9 | 65.0 | 3.5 | 3.0 | 0.113 |
| 6 | 10.0 | 76.1 | -100.1 | 67.9 | 11.9 | 3.0 | 0.096 |

The j4 = 60 deg pose was commanded and executed, but the board left the bottom
of the wrist frame (centre y 378 -> out of view), so it has no detection and is
not in the set.

## Round two: j4 57-62 deg (second board placement)

The board was moved further from the base so the low-j4 views keep it in
frame. Three poses were captured (`pnp_low_j4_raw.jsonl`):

| index | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 | reproj px |
|---|---|---|---|---|---|---|---|
| 101 | 0.0 | 76.1 | -102.9 | 60.0 | 3.5 | 3.0 | 0.090 |
| 102 | 0.0 | 76.1 | -102.9 | 57.0 | 3.5 | 3.0 | 0.095 |
| 103 | 0.0 | 76.1 | -102.9 | 62.0 | 3.5 | 3.0 | 0.091 |

A naive merge refits at 34.3 mm board spread: the three poses show the same
+42.2 mm / 0.7 deg board offset against the 13-pose model, i.e. the board
moved rigidly, not a model break. `board_alignment.json` records the
transform between the two placements and `pnp_low_j4_corrected.jsonl` holds
the three poses mapped back into the first placement. A j4 = 54.5 deg pose was
commanded and executed but the board left the bottom of the frame, so 55-56
deg is not covered.

## Merged fit (16 poses)

| quantity | value |
|---|---|
| board spread before | 46.35 mm / 3.51 deg |
| board spread after | **4.31 mm / 0.62 deg** |
| leave-one-out max | **4.82 mm / 0.92 deg** |
| fitted zeros (deg) | `[0.0, -1.57, 2.05, 0.22, -2.77, 1.10]` |
| length corrections (mm) | `[0.12, -37.3, -39.0, -7.0, 3.2]` |

Adding the low-j4 poses moves the parameters by less than 0.2 mm and 0.1 deg:
the 13-pose package already predicted j4 57-62, and the three poses confirm it
rather than changing the fit. Compared with the original 7-pose package the
length corrections stay inside its tolerance band (base z / a2 / a3 / a4 / d5
= 0 / -34 / -37 / -21 / -0.8 mm before), but a4 moves from -21 mm to -7 mm and
d5 from -0.8 mm to +3.2 mm: the j4 band is what the earlier package could not
explain.

## Applied

* `config/wrist_kinematics_piper_x.yaml` (zeros folded into the link rpy,
  length corrections on the same five axes),
* `config/cell_piper_x.yaml` `wrist_camera_left.matrix` =
  `T_flange_cam` of this fit, `calibration_id`
  `cal_flange_left_wrist_20261203_j4band`.

The pair must be applied together; the system planner keeps the URDF /
touch-point chain.

## Limits

* j4 57-89 deg is measured; **j4 55-56 deg is still extrapolation** (the board
  leaves the wrist frame below j4 57 at the second placement).
* Two board placements, two sessions, one operator. The second placement is
  aligned rigidly, so the fit depends on that alignment; the packaged model
  remains an empirical working-range model, not an identified mechanism.
* The P3 two-view tray re-test is the acceptance metric (`<= 15 mm`) and has
  not been re-run with this package.
