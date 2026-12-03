# 2026-12-03 — wrist hand-eye recalibration attempt (4 poses)

Status: **hardware session, camera-only, no commanded motion**. The 4-pose
TSAI solve **fails its gates**; the failure is a pose-dependent FK error, not
a wrong tool transform.

## Setup

* Orin, board 11 x 8 inner corners / 17 mm squares, fixed on the cell table
  (the top view confirms it did not move across the captures).
* Four poses hand-guided in teach (software never sends the teach-enable
  frame). No arm motion was commanded.
* Per pose: a 3 s `live_fused_target.py --debug-dir --view-log` run; the last
  wrist frame (after auto-exposure settles) is used. Board reprojection
  0.069-0.105 px on every pose.

| pose | joint1 | joint2 | joint3 | joint4 | joint5 | joint6 | reproj px |
|---|---|---|---|---|---|---|---|
| 1 | -4.8 | 55.2 | -86.3 | 89.4 | -0.6 | -2.0 | 0.070 |
| 2 | -4.8 | 16.4 | -42.2 | 62.4 | 1.4 | -3.3 | 0.078 |
| 3 | 83.9 | 16.9 | -44.2 | 89.5 | 62.9 | 60.0 | 0.105 |
| 4 | -3.5 | 27.8 | -120.8 | 89.9 | -6.6 | 5.7 | 0.069 |

## Result

The 4-pose TSAI solution:

* camera-axis tilt 33.34 deg (gate >= 25: pass);
* fixed-board base spread **22.75 mm** (gate <= 3 mm: fail);
* fixed-board rotation spread **3.06 deg** (gate <= 1 deg: fail).

Leave-one-out and the old calibration on the same poses:

| set | base spread mm | rotation spread deg |
|---|---|---|
| all 4 poses (new solve) | 22.7 | 3.06 |
| drop pose 1 | 11.5 | 3.01 |
| drop pose 2 | 14.4 | 2.89 |
| **drop pose 3** | **16.5** | **0.70** |
| drop pose 4 | 21.1 | 3.14 |
| 2026-11-30 matrix, same poses | 45.1 | 3.94 |

## Conclusion

* **Pose 3 (joint1 83.9 deg) is the rotation outlier.** Dropping it reduces
  the rotation spread from 3.06 to 0.70 deg; the other three poses agree in
  rotation but still show a 16.5 mm base spread.
* The board PnP is sub-0.11 px on every pose, so the inconsistency is in the
  **arm pose model**, not the board detection: the flange pose from the
  runtime FK does not match the physical arm to ~3 deg at the base-rotated
  pose, and the old 2026 tool matrix is 45 mm / 3.9 deg off at these poses.
* A single tool transform cannot reconcile these poses. A hand-eye
  recalibration alone will not meet the P3 15 mm bound; the limiter is the
  **FK/kinematics accuracy over the working range**. The next step is a
  kinematic calibration (joint zero offsets / link lengths measured across
  poses), which is a larger effort, or staying top-primary.
* The hand-eye tool and procedure remain valid; the gates did their job by
  rejecting the solve.

## Limits

* Four poses, one board position, one arm-pose region.
* No motion was commanded; teach is an operator action.
* The capture used the last frame (exposure settled); the arm was static.
