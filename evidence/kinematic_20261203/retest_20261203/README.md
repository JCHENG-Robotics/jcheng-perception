# 2026-12-03 — P3 re-test with the calibrated wrist chain

Status: **hardware session, camera-only, no commanded motion**. The
calibrated chain is active, but the top-vs-wrist tray disagreement is
unchanged (52.6 mm). The remaining gap is the wrist depth/plane tray
measurement, not the camera extrinsic.

## Setup

* One P3-like pose (joints `[27.9, 82.9, -80.5, 89.3, 1.5, 26.8] deg`), tray
  on the table, both views visible.
* `live_fused_target.py --wrist-kinematics config/wrist_kinematics_piper_x.yaml
  --view-log`, 6 s at 5 Hz, both views required.
* A/B on the same pose: the same run with and without `--wrist-kinematics`.

## Result

| quantity | value |
|---|---|
| both-view frames | 24/27 |
| top `(x, y)` | (0.1981, 0.1136 m) |
| wrist `(x, y)` | (0.1591, 0.1486 m) |
| top-vs-wrist distance | **52.55 mm** (unchanged from the nominal 52.2 mm) |
| within the 30 mm gate | 0% |

A/B wrist position at the same pose:

| run | wrist `(x, y)` |
|---|---|
| calibrated chain | (0.1587, 0.1480 m) |
| nominal chain | (0.1996, 0.1534 m) |

The calibrated chain shifts the wrist measurement by (-40.9, -5.4) mm, so the
flag is active and the chain is applied.

## Interpretation

* The board-based held-out validation (2-7 mm) says the **camera extrinsic**
  is now accurate with the calibrated chain.
* The tray measurement via `wrist_observation` is still 52 mm off the top, so
  the residual is in the **depth/plane tray fit**, not the extrinsic. The
  board PnP is monocular (no depth); the tray path uses the wrist depth, and
  that is the part the kinematic package does not cover.
* The P3 bound is therefore still not met. The next investigation is the
  wrist depth scale / plane fit for the tray (the known tray-depth
  difficulty), not another extrinsic calibration.
* Top-primary stands; the wrist metric stays Unverified for the tray target.
