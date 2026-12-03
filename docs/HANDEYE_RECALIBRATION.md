# Wrist hand-eye recalibration

The P3 four-capture result (2026-12-03) showed a 21-52 mm top-vs-wrist
disagreement that no offset + radial depth scale model explains (residual
~20 mm). The error varies with the arm pose, so the fix is a proper hand-eye
recalibration of the wrist camera, not a one-line offset.

## Procedure (supervised, camera-only)

1. Place the known **11 x 8, 17 mm** board flat in the cell, inside the wrist
   camera's view. Keep it fixed for the whole session; moving it invalidates
   the fixed-board spread check.
2. With teach enabled by hand (software never sends the teach-enable frame),
   drag the arm through **4-7 poses** with real rotation variety (the TSAI
   solve needs > 25 deg of camera-axis tilt; the 2026-11-30 set used j4 and j5
   variation). No motion is commanded during the session.
3. At each pose capture one wrist frame plus the measured joints:
   `live_fused_target.py --debug-dir DIR --view-log DIR/views.jsonl
   --duration-s 2 --frames 1` (the debug image is saved before the tray
   observation, so a board frame is kept even though the board is not a tray).
4. Build `DIR/poses.jsonl` (`index`, `path`, `joints_deg`) from the view log's
   measured joints, then run
   `python3 scripts/handeye_calibrate.py detect --dir DIR --system-root
   ~/jcheng-system` and `... calibrate --dir DIR`.
5. Gates: board reprojection <= 1 px per pose, fixed-board base spread
   <= 3 mm, rotation spread <= 1 deg, camera-axis tilt >= 25 deg. If a gate
   fails, add poses or fix the board, do not accept the solve.
6. Update `config/cell_piper_x.yaml` `wrist_camera_left.matrix` and its
   `residual`/`evidence` fields, then repeat the P3 four-capture measurement;
   the target is <= 15 mm per capture. Keep the old calibration id in the
   changelog so the rollback is one commit.

## Tool

`scripts/handeye_calibrate.py` (ROS-free, OpenCV only) detects the board with
`findChessboardCornersSB`, solves the pose with `SOLVEPNP_IPPE`, and runs
`cv2.calibrateHandEye` (TSAI) with the runtime kinematics (`ArmChain`) and the
wrist intrinsics from the 2026-11-30 calibration. A synthetic test recovers a
known flange->camera transform to < 1 mm / 0.5 deg.

## Status

Tool ready and tested; the recalibration capture is pending. Until it lands,
moving-target servo stays top-primary (top 1.0 / wrist 0) and the wrist metric
is Unverified.
