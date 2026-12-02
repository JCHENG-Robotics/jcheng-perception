# Dual-camera servo target — live bring-up 2026-12-02

> **Status: Inconclusive (camera-only).** Both cameras opened by serial, the
> top view produced a target, and the wrist view fail-closed. The cell's tray
> was leaning, not flat on the table, and the arm's teach pose put the wrist
> camera behind the gripper jaws with no view of the tray. No arm motion or
> motion command was sent.

## Setup

| Item | Value |
|---|---|
| Host | `ckw@192.168.5.31:22` (AGX Orin) |
| Cameras | top Gemini 335L `CP2C8630023G`; left wrist Gemini 305 `CV2F861000LH` |
| Capture | `scripts/live_fused_target.py`, 640x480 MJPG, 6 s at 4 Hz |
| State | read-only `PiperCanBridge(FIXED_CELL_FOLLOWER).read_state(1.0)` |
| Joints | j1 2.056, j2 -0.408, j3 1.118, j4 17.378, j5 2.933, j6 2.830 deg |
| Controller | `ctrl_mode=2` (teach); no gateway process on 8768 |
| Motion | none |

The state was read through the read-only PiPER bridge because the gateway was
not running. The joints are outside the 0 rad envelope (j2 < 0, j3 > 0); that
is the physical teach pose, not a command.

## Result

- Both SDK pipelines opened and captured; the script wrote 32 targets to
  `/tmp/servo_target.json`.
- **Top view**: produced a target at cell `(0.3275, 0.0164, 0.017)` m, yaw
  `25.1 deg`. The top image shows the white compartment tray **leaning**
  against the black fixture, not lying flat; a 128 x 86 mm top-face assumption
  is not valid for this pose.
- **Wrist view**: rejected by the footprint/cell-window gates. The wrist image
  is very dark and shows the gripper jaws in the foreground; the tray is not in
  view at this teach pose. The far bright blob was not accepted as a tray.
- Fusion therefore fell back to top-only (`weights {top_335l: 1.0}`) under
  `--allow-single-view`; the dual-camera path was not exercised successfully.

## Debug artifacts

On the Orin and copied to the operator laptop (`/tmp/servo_debug/`):
`top_0000.png`, `wrist_0000.png`, `wrist_depth_0000.npy` (one frame per
target). They are not committed: the frames show the cell/operator.

## Precondition for the next live run

1. Place the tray **flat** on the reachable table with its top face visible.
2. Put the arm at a pose where the wrist camera sees the tray and the gripper
   jaws do not occlude it (teach-mode hand positioning or a separately
   authorized recovery; no motion was commanded here).
3. Rerun `scripts/live_fused_target.py` **without** `--allow-single-view`; the
   target must show both `top_335l` and `wrist_305` weights.
4. Feed the fused target to `jcheng-system/deploy/piper-cell/servo_mve.py
   --dry-run`; the current teach pose is outside the joint envelope, so the
   servo dry-run will fail closed until the arm is in-envelope.

## Limitations

- The wrist depth scale is unverified; the top/wrist absolute chains differ by
  (28, 11, 41) mm at the 2026-11-30 board. The fused target is a local
  correction, not a metrology claim.
- No hardware servo is claimed; the system Phase 1 is dry-run only.
