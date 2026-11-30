# Cell frame calibration — 2026-11-30

> Evidence class: **operator-side static session**. Hardware claimed: **yes,
> static only**. No CAN frame was sent, no arm motion occurred and no task was
> executed. The follower was disabled and outside the URDF command envelope;
> the gateway was `DISARMED`; `piper_web`/`piper-capture` were not running.
> Verification: `cell -> camera_color_optical_frame` = **Partially verified**;
> top and left-wrist intrinsics = **Partially verified**; `cell -> base_link`
> and the TCP tool offset = **Unverified**. No absolute-accuracy claim is made.

## 1. Session

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Host | AGX Orin `192.168.10.101`, user `ckw` |
| Operator | owner, on site |
| Authorization | owner-directed static measurements in the ZCode session; no arm motion |
| Robot | `agilex.piper-x`, left follower (`can_follower1`), right leader read-only |
| Gateway | manual `piper_gateway_node` PID 491284, `DISARMED`, no lease |
| Capture service | started later by the operator; `connected:false`, `episodes=0`, exited cleanly; it held `/dev/video14` until exit |
| Follower state at start | `enable=false`, `ctrl_mode=0`, joints `[-1.407, -2.413, 1.915, 34.456, 2.553, 14.761]`° |
| TX check | `can_follower1` 537212 -> 537212; `can_leader1` 190 -> 190 |

The follower pose is outside the URDF command envelope (`j2 >= 0`, `j3 <= 0`).
No `step`, `trajectory`, gateway motion or hand reposition was performed.

## 2. Cell datum and `cell -> base_link`

- Cell origin: table point under the base mounting-pattern centre.
- Axes: +X = base forward, +Y = base left, +Z = up, right-handed, metres.
- Table plane: `z = 0`.
- The base sits on a measured **10.58 mm** spacer; `base_link` (URDF origin at
  the base bottom) is therefore 10.58 mm above the table.
- `T_cell_base` = pure translation `(0, 0, 0.01058)`.
- Method `caliper`; verification **Unverified**: the base pattern centre is
  assumed to coincide with `base_link`, and no touch-point check was made.

```text
T_cell_base =
  [1, 0, 0, 0]
  [0, 1, 0, 0]
  [0, 0, 1, 0.01058]
  [0, 0, 0, 1]
```

## 3. Top camera intrinsics

- Camera: Gemini 335L, serial `CP2C8630023G`, `/dev/video6`, 640x480 MJPG.
- Board: 12x9 squares = **11x8 inner corners**, 17 mm square, 9 mm thick,
  flat and rigid.
- 30 views, board handheld at 20–40 cm above the table, 27–60° board-plane
  tilt range.
- OpenCV `calibrateCameraExtended`, free principal point.
- Reprojection RMS **0.164 px**; per-view errors 0.14–0.20 px.

```text
K = [366.482, 0.000, 322.811
     0.000, 369.152, 249.110
     0.000, 0.000, 1.000]
D = [-0.05273, 0.34836, -0.00049, 0.00059, -1.14354]   # k1,k2,p1,p2,k3
std = [2.955, 1.264, 1.272, 5.422, 0.020, 0.281]
```

A first 24-view burst was rejected: 13 views had zero corner shift and the
total board-plane variation was about 2°, producing `fx=546.5 / fy=1033.5`
(an impossible 1.9:1 aspect ratio). Those images are not used.

The k3 term is large because the lens is wide and the board is small in the
frame. A fixed-principal-point solve gives `fx=371.6 / fy=370.3`, within 1.4%
of the free solve; the free solve is recorded.

## 4. Top camera extrinsics `cell -> camera_color_optical_frame`

Board was placed flat on the table with the long (12-square) edge along +Y and
the short (9-square) edge along +X. Marked inner corners, measured from the
cell origin:

```text
A = (325,   0) mm    # nearest the base
B = (325,  17) mm    # A + 17 mm along the long edge (+Y)
C = (342,   0) mm    # A + 17 mm along the short edge (+X)
board top surface z = 9 mm
```

The final image has no ruler on the board (an earlier image with a metal ruler
was rejected because corner detection failed). 88 inner corners were detected
and refined with `cornerSubPix`.

```text
T_cell_cam =
  [ 0.066616304070,  0.782413595118, -0.619185944774, 0.609461515531]
  [ 0.997755595136, -0.056456426106,  0.036006170658, 0.081259498225]
  [-0.006785308106, -0.620194838841, -0.784418460688, 0.462862133884]
  [ 0.000000000000,  0.000000000000,  0.000000000000, 1.000000000000]
```

- Camera position in cell: `(0.609, 0.081, 0.463)` m.
- Optical axis in cell: `(-0.619, 0.036, -0.784)`; the camera looks down and
  back toward the arm, consistent with a front-mounted top view.
- Board distance: 0.506 m.
- Reprojection RMS **0.204 px**, max **0.408 px**.
- 3D error on the board plane: RMS **0.293 mm**, max **0.582 mm**.
- 4-fold cross-validation (22 held-out corners per fold):

| Fold | Reprojection RMS (px) | Plane RMS (mm) | Plane max (mm) | Pose dT (mm) | Pose dR (deg) |
|---|---|---|---|---|---|
| 0 | 0.206 | 0.289 | 0.448 | 0.571 | 0.063 |
| 1 | 0.225 | 0.324 | 0.563 | 0.493 | 0.054 |
| 2 | 0.209 | 0.309 | 0.577 | 0.275 | 0.029 |
| 3 | 0.203 | 0.282 | 0.485 | 0.386 | 0.042 |

The A-corner assignment is unambiguous: the two solutions with the camera
above the table place A at the image top-left (camera position
`(0.609, 0.081, 0.463)`, looking `-X`) or bottom-right (`(0.160, 0.089,
0.463)`, looking `+X`). A is the corner nearest the base, which is the image
top edge, so the top-left solution is the physical one.

## 5. Left wrist camera intrinsics

- Camera: Gemini 305, serial `CV2F861000LH`, `/dev/video14`, 640x480 MJPG.
- Board: 11x8 / 17 mm, same board as the top camera.
- 36 accepted views; board width 189–255 px, view angles 168.5–177.8°.
- OpenCV `calibrateCameraExtended`, free principal point, RMS **0.117 px**.

```text
K = [369.732, 0.000, 319.188
     0.000, 369.880, 240.875
     0.000, 0.000, 1.000]
D = [-0.01665, 0.00541, 0.00040, 0.00067, 0.00289]
std = [0.960, 0.955, 0.321, 0.368, 0.002, 0.007]
```

A fixed-principal-point solve gives `fx=367.524 / fy=367.647`, RMS 0.117 px,
within 0.6% of the free solve; the free solve is recorded. Two earlier
attempts were rejected: one had only two flat poses (free `fx=185.5`, a
degenerate planar solution), the other was completely static. A third capture
returned no frames because the operator-side capture service held
`/dev/video14`; that service was `connected:false`, had `episodes=0`, and
exited cleanly without sending an arm command.

Verification **Partially verified**: one session, one board, free/fixed solves
agree. The wrist hand-eye `T_ee_cam` is **not** calibrated here.

## 6. TCP tool offset

The physical parallel-jaw gripper is **not** the URDF
`piper_x_with_gripper` model. The TCP is therefore a measured tool offset on
the moving `flange_link`, not a static cell edge and not a URDF-derived value.

- Flange face to fingertip midpoint: **53.53 mm**, along the tool axis.
- Centred, no lateral offset.
- Gripper gap: **25.4 mm closed**, **126.53 mm open**, stroke **101.13 mm**.
- URDF gripper joint 0–0.1 m maps to `gap_mm ≈ 25.4 + 1011.3 x q` (the 1.13 mm
  difference from the 100 mm nominal stroke is recorded).
- `T_flange_tcp` = translation `(0, 0, 0.05353)`; rotation identity assumed.
- Verification **Unverified**: the jaw axis, any flange tilt and the fingertip
  geometry were not independently measured.

```text
T_flange_tcp =
  [1, 0, 0, 0]
  [0, 1, 0, 0]
  [0, 0, 1, 0.05353]
  [0, 0, 0, 1]
```

## 7. What is not verified

- Base mounting-pattern centre vs `base_link` origin (assumed coincident).
- TCP tilt, jaw-axis direction, finger compliance and effort.
- Touch-point check of `cell -> base_link`.
- Wrist hand-eye `T_ee_cam` (the wrist intrinsics above are measured; the
  eye-in-hand transform is not).
- Thermal drift, repeated sessions, and any absolute-accuracy claim.
- The camera exposure was set manually to 200 / gain 24 for the calibration;
  it was restored to auto mode after the session.

## 8. Raw data

The raw images remain outside the repository on the Orin:

```text
~/Areas/robotics-lab/cell_frame_20261130/
  top_intrinsics2/            30 accepted top intrinsic views
  wrist_intrinsics4/          40 wrist images, 36 accepted
  top_flat_extrinsic2.png     accepted flat board image
  top_intrinsics_result.json
  top_extrinsic_result.json
  wrist_intrinsics_result.json
```

The repository includes the three result JSONs, a board-only crop of the flat
image and the wrist-camera view. No image containing people is committed.

## 9. Reproduction

1. Use the 11x8 / 17 mm board and the cell datum above.
2. Top intrinsics: `calibrateCamera` with the 30 images, 640x480.
3. Wrist intrinsics: `calibrateCamera` with the 36 accepted images, 640x480.
4. Top extrinsic: `solvePnP` with A/B/C and the 17 mm grid, board `z = 9 mm`.
5. Cross-check with a held-out corner split; do not accept a solve whose
   `fx/fy` ratio departs from 1, whose camera lies below the table, or whose
   free/fixed-principal-point solves disagree by more than ~1%.
6. Re-run `python3 scripts/cell_frame.py --config config/cell_piper_x.yaml
   validate --check-evidence` after any edit.
