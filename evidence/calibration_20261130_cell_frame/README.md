# Cell frame calibration — 2026-11-30

> Evidence class: **operator-side static/teach session**, plus one
> operator-authorized adapter-gated wrist hand-eye trajectory (§7). Hardware
> claimed: **yes**. §1–6 are static only: the follower was hand-guided in teach
> mode and sent **no CAN motion frame**; the gateway was `DISARMED`; the
> operator-side capture service was started later, reported `connected:false`
> and `episodes:0`, and exited cleanly. §7 sent follower motion through the
> operator adapter under a preview token. Verification:
> `cell -> base_link` = **Partially verified**;
> `cell -> camera_color_optical_frame` = **Partially verified**; top and
> left-wrist intrinsics = **Partially verified**; TCP = **Unverified**;
> `flange_link -> wrist camera` = **Partially verified**. No
> absolute-accuracy claim is made.

## 1. Session

| Item | Value |
|---|---|
| Date | 2026-11-30 |
| Host | **`ckw@192.168.5.31:22`** (AGX Orin). The session started on `192.168.10.101`; the Orin moved to the `192.168.5.x` USB-Ethernet network and the new SSH host key was confirmed and trusted. |
| Operator | owner, on site |
| Authorization | owner-directed static/teach measurements; no CAN motion frame |
| Robot | `agilex.piper-x`, left follower (`can_follower1`), right leader read-only |
| Gateway | manual `piper_gateway_node` PID 198807, `DISARMED`, no lease |
| Capture service | started later; `connected:false`, `episodes:0`, exited cleanly; it held `/dev/video14` until exit |
| Follower mode | teach (`ctrl_mode=2`, `teach_status=1`), hand-guided |
| CAN | `can_leader1`/`can_follower1` up; no motion frame from this session; the adapter probe shows `tx` unchanged |

The cell datum is the table point under the **base front edge centre**. The
base front edge is **56 mm ahead of `base_link`**; the base sits on a measured
**10.58 mm** spacer. Table plane: `z = 0`. Axes: +X forward, +Y **left**,
+Z up (right-handed). The operator measures y positive to the right, so
`cell_y = -operator_y`; this is why C (operator right, +200) is cell
`y=-200` and D (operator left, -200) is cell `y=+200`.

## 2. `cell -> base_link` and the touch points

The follower was hand-guided so the **fingertip midpoint** touched four tape
marks. Each pose was read with the read-only `piper_adapter.sh probe`; no
frame was sent. FK uses the `piper_x` modified-DH table, the measured
**150 mm** full flange-to-fingertip tool, and the front-edge cell datum.

| Point | cell (m) | joints (deg) | base TCP (m) | residual (mm) |
|---|---|---|---|---|
| A | `(0.300, 0.000, 0)` | `[0.663, 107.141, -68.033, 56.387, 0.468, 1.908]` | `(0.3560, 0.0026, -0.0132)` | `(0, -2.6, +2.6)` |
| B | `(0.500, 0.000, 0)` | `[0.524, 145.256, -134.808, 80.542, 0.649, 0.0]` | `(0.5458, 0.0029, -0.0111)` | `(+10.2, -2.9, +0.5)` |
| C | `(0.300, -0.200, 0)` | `[-28.668, 114.343, -79.512, 57.918, 1.497, -30.175]` | `(0.3568, -0.2006, -0.0119)` | `(-0.8, +0.6, +1.3)` |
| D | `(0.300, +0.200, 0)` | `[30.679, 114.311, -79.541, 59.141, 0.0, 34.092]` | `(0.3475, 0.2061, -0.0118)` | `(+8.5, -6.1, +1.2)` |

The four-point rigid fit (Kabsch):

```text
T_cell_base(fit) =
  [ 0.99983,  0.01715,  0.00624, -0.05143]
  [-0.01715,  0.99985,  0.00028,  0.00414]
  [-0.00624, -0.00039,  0.99998,  0.01449]
  [ 0.00000,  0.00000,  0.00000,  1.00000]
```

- In-sample translation RMS **4.69 mm**, max **6.19 mm**, angular proxy
  **1.77°**;
- leave-one-out worst hold-out error **8.83 mm** (B);
- A/C are within 3 mm; B/D carry ~10 mm of hand-guided positioning error at
  the extended/side poses, so the proposed 5 mm max is exceeded. The config
  keeps the design translation from the front edge and spacer, with this
  residual recorded; the fit is not used to redefine the cell axes.

The recorded `cell -> base_link` edge is the design translation:

```text
T_cell_base =
  [1, 0, 0, -0.056]
  [0, 1, 0, 0]
  [0, 0, 1, 0.01058]
  [0, 0, 0, 1]
```

Verification **Partially verified**: the front edge to `base_link` 56 mm comes
from the touch/FK combination and the operator's datum measurement; the base
pattern centre is assumed to coincide with `base_link`. No absolute-accuracy
claim.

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

## 4. Top camera extrinsics `cell -> camera_color_optical_frame`

The board was placed flat with its **centre on the arm/camera centreline**;
its A inner corner is at cell `y=-85 mm`, B at `y=-68 mm`, C at `(342,-85) mm`
(the original A/B/C y=0/17 mm were board-edge coordinates; the board centre is
85 mm from that edge). The inner-grid centre is therefore
`(0.3845, 0, 0.009)` m: A plus 85 mm along the long (+y) axis and 59.5 mm
along the short (+x) axis. An earlier `centre_cell_m` of 0.41 m mixed the
long-axis offset into x; it is corrected in `top_extrinsic_result.json` and
`summary.json`. Re-solving the accepted image with
`scripts/cell_target.py` measures `(0.3846, 0.0038, 0.009)` at 0.113 px RMS.
The top-camera bracket is **directly in front of the
arm with no lateral offset**, so the camera y is recorded as 0; PnP gives
`y=-3.7 mm`.

- Camera position in cell: `(0.609, 0, 0.463)` m.
- Optical axis in cell: `(-0.619, 0.036, -0.784)`; the camera looks down and
  back toward the arm.
- Board distance: 0.506 m.
- Reprojection RMS **0.204 px**, max **0.408 px**.
- 3D error on the board plane: RMS **0.293 mm**, max **0.582 mm**.
- 4-fold cross-validation (22 held-out corners per fold): plane RMS
  0.282–0.324 mm, plane max 0.448–0.577 mm, pose variation 0.275–0.571 mm /
  0.029–0.063°.

```text
T_cell_cam =
  [ 0.066616304069,  0.782413595112, -0.619185944783, 0.609461515535]
  [ 0.997755595136, -0.056456426108,  0.036006170652, 0.000000000000]
  [-0.006785308113, -0.620194838849, -0.784418460682, 0.462862133881]
  [ 0.000000000000,  0.000000000000,  0.000000000000, 1.000000000000]
```

The earlier `y=+0.081259` solution was the board-edge offset: it placed the
camera 0.17 m from the physically centred board. The corrected, centred-board
PnP gives `y=-3.7 mm`; the bracket measurement records 0.

## 5. Left wrist camera intrinsics

- Camera: Gemini 305, serial `CV2F861000LH`, `/dev/video14`, 640x480 MJPG.
- The camera is mounted at the wrist, angled **30° downward**; this is the
  mount prior for the wrist hand-eye, which is **not** calibrated here.
- 36 accepted views; board width 189–255 px, view angles 168.5–177.8°.
- Free solve `fx=369.732 / fy=369.880`, RMS **0.117 px**; the fixed
  principal-point solve `fx=367.524 / fy=367.647` agrees within 0.6%.

```text
K = [369.732, 0.000, 319.188
     0.000, 369.880, 240.875
     0.000, 0.000, 1.000]
D = [-0.01665, 0.00541, 0.00040, 0.00067, 0.00289]
```

Two earlier attempts were rejected: one had only two flat poses (free
`fx=185.5`, degenerate), the other was completely static. A third capture
returned no frames because the operator-side capture service held
`/dev/video14`; that service reported `connected:false`, `episodes:0`, and
exited cleanly without sending an arm command.

## 6. TCP tool offset

The physical parallel-jaw gripper is **not** the URDF
`piper_x_with_gripper` model. The TCP is a measured tool offset on the moving
`flange_link`, not a static cell edge and not a URDF-derived value.

- **Full flange face to fingertip midpoint: 150 mm** (caliper).
- **53.53 mm is the finger length only**, not the flange-to-tip distance.
- Centred, no lateral offset.
- Gripper gap: **25.4 mm closed**, **126.53 mm open**, stroke **101.13 mm**.
- `T_flange_tcp` = translation `(0, 0, 0.150)`; rotation identity assumed.
- Verification **Unverified**: jaw axis, flange tilt and finger compliance
  are not independently measured.

```text
T_flange_tcp =
  [1, 0, 0, 0]
  [0, 1, 0, 0]
  [0, 0, 1, 0.150]
  [0, 0, 0, 1]
```

## 7. Left wrist hand-eye `flange_link -> camera`

Measured **after** the static session, in the same operator-authorized
calibration scope. The follower executed an adapter-gated 7-waypoint wrist
trajectory (`plan5`, TSAI-informative: j4 15.7–32.0°, j5 −10.1–18.0°, j6 fixed
at 12°), 29.7 s total at ≤3.0 °/s; the operator kept the cell clear. The wrist
camera streamed 1021 frames; 225 sampled frames solved the 11×8 / 17 mm board
PnP (median reprojection **0.09 px**, max 0.27 px). Measured joints were
interpolated from the adapter's CAN tick clock (`rx_packets` at a constant
2421 Hz; tick gaps median 50.0 ms), so every frame carries the real pose, not
the command cache.

- Method: **TSAI** `cv2.calibrateHandEye`, URDF `piper_x` FK to `link6`,
  measured wrist intrinsics.
- 39 time-spread poses (0.5 s) from 7 segments; **225 detections** total.
- Fixed-board consistency: the board maps to one `base_link` pose with
  **3.12 mm max / 1.28 mm RMS** translation spread and **0.54°** rotation
  spread over all 225 frames (2.62 mm for the 39 solve poses).
- Method agreement on the same samples: TSAI/PARK/HORAUD/DANIILIDIS within
  **1 mm**; ANDREFF differs (20–33 mm, local minimum).
- Leave-one-segment-out: `T_flange_cam` varies by **at most 1 mm**.
- Measured optical axis **25.5°** from the flange z axis; the mount is
  nominally 30°, so the prior is **not** confirmed.

```text
T_flange_cam (OpenCV optical frame) =
  [ 0.997079,  0.071270,  0.027478, -0.010096]
  [-0.076159,  0.900041,  0.429098, -0.058408]
  [ 0.005850, -0.429937,  0.902840,  0.037709]
  [ 0, 0, 0, 1]
```

**Cross-check and its limit.** An independent top-camera direct solve gives the
same rotation (1.7° difference) but a translation 30–44 mm away. The absolute
board position implied by the wrist chain differs from the top-camera chain by
(28, 11, 41) mm. The hand-eye uses only relative motions, so the board drops out
of the solve; the gap is in the two **world anchors** — the top camera's
translation is tape/centreline-anchored and the board was moved between
sessions (the current top view puts its centre at cell `x=0.4595`, +75 mm from
the top-extrinsic session). The FK itself is touch-validated to ~5 mm only at
the extended touch poses; the ~4 cm arm-vs-top-image offset at the folded
hand-eye pose shows the URDF absolute accuracy outside that region is not
cm-level. Do not use the FK for absolute cell poses at folded configurations
without an independent check.

- Verification **Partially verified**: relative transform internally
  consistent and method-stable; absolute translation not cross-validated.
- The transform is recorded as `tools.wrist_camera_left` on `flange_link`
  (dynamic parent), not as a static cell edge.

## 8. What is not verified

- Base pattern centre vs `base_link` origin (assumed coincident).
- TCP tilt, jaw-axis direction, finger compliance and effort.
- The 56 mm front-edge-to-`base_link` distance and the four touch points:
  hand-guided, max 8.83 mm leave-one-out.
- Wrist hand-eye absolute translation against an independent reference; the
  30° mount prior (measured 25.5°); thermal drift, repeated sessions, and any
  absolute-accuracy claim.
- FK absolute accuracy at folded configurations (see §7).

## 9. Raw data

The raw images and probe logs remain outside the repository on the Orin,
reached at **`ckw@192.168.5.31:22`**:

```text
~/Areas/robotics-lab/cell_frame_20261130/
  top_intrinsics2/            30 accepted top intrinsic views
  wrist_intrinsics4/          40 wrist images, 36 accepted
  top_flat_extrinsic2.png     accepted flat board image
  top_intrinsics_result.json
  top_extrinsic_result.json
  wrist_intrinsics_result.json
  touch_points.json           A/B/C/D cell/base pairs and joints
  cell_fit_result.json        four-point fit and leave-one-out
  handeye/                    wrist hand-eye run (plan5)
    plan5.json                7-waypoint 29.7 s trajectory
    trajectory5.jsonl         adapter log (ticks, settles, COMPLETED)
    frames/                   1021 wrist frames + frames.jsonl
    frames4/                  plan3/4 frames, rejected (finger occlusion)
    pnp5.jsonl                225 per-frame PnP + measured pose rows
    handeye5.json             TSAI result and board-spread metrics
    handeye_process.py        detect/calibrate script (copy in this repo)
```

The repository includes the result JSONs, the touch points, a board-only crop
of the flat image and the wrist-camera view. No image containing people is
committed.

## 10. Reproduction

1. Use the 11x8 / 17 mm board and the cell datum above (base front edge,
   table z=0, +Y left).
2. Top intrinsics: `calibrateCamera` with the 30 images, 640x480.
3. Wrist intrinsics: `calibrateCamera` with the 36 accepted images, 640x480.
4. Top extrinsic: place the board centred on the arm/camera centreline
   (A at cell y=-85 mm); `solvePnP` with the 17 mm grid, board `z=9 mm`.
5. Touch points: hand-guide the fingertip midpoint to A/B/C/D; read with the
   read-only probe; FK with the 150 mm tool; fit and leave-one-out.
6. Do not accept a solve whose `fx/fy` ratio departs from 1, whose camera lies
   below the table, or whose free/fixed-principal-point solves disagree by
   more than ~1%.
7. Wrist hand-eye: the adapter preview must pass, the wrist frames and the
   adapter tick log must come from the same run, and the fixed-board spread
   must be < 5 mm / 1 deg before the transform is used. Include at least
   25 deg of j5 pitch (TSAI refuses smaller motion with
   `Not enough informative motions`).
8. Re-run `python3 scripts/cell_frame.py --config config/cell_piper_x.yaml
   validate --check-evidence` after any edit.
