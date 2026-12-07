# Changelog

All notable changes to this project are documented here. Format based on
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); this project follows
[Semantic Versioning](https://semver.org/).
The `Unreleased` entries predate the documentation standard and are kept in
their original narrative order.

## [Unreleased]

- Top-camera correction withdrawn, baseline restored (2026-12-05): the
  `+27 mm` `view_bias` measured on 2026-12-04 is **not adopted**. Three real
  positions (seated slot, two flat poses) showed the camera x error changes
  sign across the table (+7.7 mm at the slot, -11.4 mm in the far quadrant)
  and the y error changes sign too, so a constant offset is not the right
  model; the edge is the untouched measured PnP matrix again, and the
  detector emits raw poses. `scripts/top_edge_height.py` solves the plane
  height the edge fit effectively uses from one independent truth point
  (slot: h = 0.012 +- 0.003 m at 1.8 mm of x per mm of height; default left
  at 0.017 until a known-height physical check). The model-selection gate is
  revised: fit/validation split (`role: validation`, scored with
  `evaluate_holdout`), the residual gate is `max(3 mm, 2 sigma)`, a similarity
  needs >= 5 fit points and must beat a translation by >= 1 sigma, a failing
  validation set vetoes the model, and `inconclusive` is a valid result. The
  agreed study is 9 fit + 3 validation positions with wrist-chain truth and
  physical references where available (`docs/TOP_CALIB_MULTIPOINT.md`).
  `scripts/wrist_tray_truth.py` provides that reference measurement: it
  composes the working-range chain and the calibrated hand-eye from one wrist
  image plus the bus joints, fits the known rectangle, and warns when the pose
  leaves the fitted band. `scripts/study_sample.py` composes one study sample
  from a top frame, a wrist frame and the joints (wrist truth seeds the raw top
  fit, height-aware so the two-height design converges), and
  `docs/STUDY_9PLUS3_RUNBOOK.md` is the field runbook: 12 positions, commands,
  abort rules and the decision table. The analysis now fits the plane height
  **together with** the lateral model (`plane_calib.fit_height_and_lateral`):
  the per-sample ray slope turns the known tray height into a cell offset, one
  shared height offset is fitted by minimising the translation model, and the
  report prints `delta`, the effective height, `sigma_delta` and the
  prediction penalty - the last being the number that matters at a new
  position. The gate and `inconclusive` semantics are unchanged.

- Multi-point top-camera calibration (2026-12-04): `scripts/top_calib_multipoint.py`
  fits identity / translation / similarity / affine plane corrections from
  4–6 known points and reports in-sample **and** leave-one-out residuals, so
  the single-point `view_bias` can be confirmed or replaced by evidence
  instead of one guess. It always runs the raw detector (no registered bias),
  refuses a partial set, and recommends a model with a conservative gate
  (translation only if worst ≤ 3 mm, |scale-1| ≤ 2 %, |rotation| ≤ 0.5°).
  `box_target.py` and `depth_target.py` gain `--no-view-bias` for this and for
  evidence reproduction. New `plane_calib` core module, sample-manifest
  template `config/top_calib_samples.example.yaml`, procedure
  `docs/TOP_CALIB_MULTIPOINT.md`. No config value changed: the tool produces
  the numbers, the operator still pastes them after review. The sample
  collection is `scripts/top_calib_collect.py` (raw pose + truth + source per
  call, duplicate/frame/detection gates, `--print-only`), and the seed grid
  scan is now `known_rectangle.scan_seeds` so the operator CLIs share one
  implementation.
- Working-plane corrections in the PiPER X cell registry (2026-12-04): two
  constant terms measured on the real robot are now part of
  `config/cell_piper_x.yaml` instead of being re-added by hand each run.
  The top-camera edge gains a `view_bias` of `+27 mm` on cell x (a top
  detection under-reported cell x by 27 mm; one real pick plus a 26.93 mm
  place residual closed the loop). It is applied to the emitted target by
  `box_target.py`, `depth_target.py` and `depth_target_node.py`, not to the
  measured camera pose, so the detector output and the committed evidence
  stay reproducible; `cell_target.py` stays raw on purpose. `tools.tcp_left`
  gains `f = +7 mm` along cell +x as translation y (flange -y at the grasp
  orientation), so the tool point is the in-jaw tray centre. A new optional
  `tools[].jaw` block records the opening mapping (`command_to_mm: 1000`,
  three measured points; the loader rejects a sample more than 1 mm off the
  model) and `tilt_deg: null`.
  Limitation, recorded in `evidence/calibration_20261204_working_plane/`:
  `b` is verified at one working point only (x ~ 0.35 m) and stays
  `Partially verified`; `f` is Unverified and tilt is unmeasured; cell y is
  not corrected.
- slot target long-side correction (2026-12-04): the two long pocket
  walls are exactly 86 mm apart (the tray and the fixture are the same
  128 x 86 mm, differing only in depth), but the 2026-12-01 free fit
  measured 75.2 mm and sat -2.04 mm off the tray midline. `slot_from_edges`
  now takes the seated tray's silhouette centre as the transverse
  reference and reports the free offsets as a diagnostic
  (`width_used_mm`, `long_pair_bias_mm`); a pair that disagrees with
  the midline by more than `--max-size-error` fails closed. The
  recorded target moves from `(0.19908, 0.00044)` to
  `(0.19905, 0.00248)` m; yaw is unchanged at `0.973 deg`.
- Jazzy-only baseline (2026-12-02): the `ros-build-humble-edge` CI job is
  retired and the supported build path is Jazzy. The Pi 5 Humble vendor
  container is frozen and no longer CI-gated; it must be rebuilt on Jazzy
  before any new edge deployment. No package code changed.

- JCR-MMR-002 bottle-brand detector documented (2026-12-03): `docs/JCR-MMR-002_BOTTLE_BRAND.md`
  records the two-stage YOLO-World + DINOv2/HSV reference profile, its
  parameters (imgsz 1280, conf/iou 0.2/0.5, wrist event window, brand/negative
  sets), known weaknesses and the `1015` dataset rights (internal-only,
  `consent: not recorded`, `redistribution: none`). ADR 0005
  (`docs/adr/0005-promptable-detector-licence-boundary.md`) keeps the
  promptable detector **optional and non-default**: Ultralytics YOLO-World is
  **AGPL-3.0**, no weights or brand reference images enter git, runtime/service
  use needs legal sign-off or a commercial licence, and the optional annotation
  code stays in `jcheng-learning`. `LICENSE-REVIEW.md` gains the YOLO-World row;
  only `config/jcr-mmr-002_bottle_brand.yaml` is added here. No runtime import and no
  motion command.
- Wrist depth audit and tray-plane fix (2026-12-03): `_sample_corner_depth`
  treats an out-of-frame corner as NaN (no wrapped slice) and drops the
  65535/zero sentinels; the fallback deprojects undistorted corners; the tray
  depth path samples a 7x7 inset grid and fits the tray-top plane instead of
  gating on corner heights; a view without a usable depth plane raises
  `ServoObservationError` ("wrist view rejected") instead of blending a biased
  monocular rectangle. A three-pose re-capture with the depth path active is a
  **negative** result: 59-69 mm wrist-to-top (vs 52.6 mm fallback) with a
  pose-dependent residual, pointing at the j4 58-74 deg kinematic gap.
  `docs/WRIST_DEPTH_AUDIT.md`; `evidence/wrist_capture_20261203/`;
  `evidence/two_view_20261203/`. The P3 15 mm bound stays unmet, top-primary
  stands and the wrist metric stays Unverified.
- Operator camera preview retired (2026-12-03): the independent preview service
  (`deploy/preview/`, its systemd user unit and tests) is removed; the
  perception producer is the only camera owner and `--preview-jpeg` publishes
  `<top|wrist>.jpg` copies. Colour profile falls back MJPG -> RGB -> YUYV.

- Wrist kinematic package, j4 extension (2026-12-03): six new fixed-board poses
  at j4 65-89 deg (commanded motion, operator-authorized) merged with the
  seven 2026-12-03 poses refit the 23-parameter package over 13 poses: board
  spread 43.46 mm -> **4.32 mm** (0.62 deg), leave-one-out max **5.10 mm**
  (0.97 deg). `config/wrist_kinematics_piper_x.yaml` and the
  `wrist_camera_left` matrix in `config/cell_piper_x.yaml` are updated
  together (`calib_flange_left_wrist_20261203_j4band`). The a4/d5 corrections
  move (-21 -> -7 mm, -0.8 -> +3.3 mm), which is what the 7-pose set could not
  explain. j4 57-89 deg is measured; 55-56 deg is still extrapolation (the
  board leaves the wrist frame below j4 57); the P3 two-view tray re-test
  (<= 15 mm) is not re-run yet. Evidence
  `evidence/kinematic_20261203/j4ext_20261203/`.
- Camera preview removed (2026-12-03): the independent operator preview
  service (`deploy/preview/`, its `systemd --user` unit and
  `tests/test_camera_preview.py`) is retired, together with the
  `perception-owner` hand-off file. The perception producer is now the only
  process that opens the cameras; with `--preview-jpeg` it publishes
  `<top|wrist>.jpg` copies and every other tool (the calibration capture,
  diagnostics) reads those copies instead of enumerating or opening a device.
  Colour-profile selection falls back **MJPG → RGB → YUYV** (`_color_profile`):
  this Orin USB tree streams no MJPG colour frames on either Gemini camera, so
  asking for MJPG starts a pipeline that never delivers a frame. MJPG bytes are
  still written through to the tap unchanged; a non-MJPG frame is encoded once.
  Ops rules that stay: exactly one producer per run, and never share a USB hub
  with the CAN adapters (power and bandwidth).
- Wrist tray audit (2026-12-03): the P3 two-view residual (52.6 mm) is the
  fixed-height monocular fallback, not a depth/plane fit — all 143 wrist
  records across the P3 captures and the retest carry the fallback constants
  (z 0.017, sigma 0.006) because the depth gate rejects the cropped, oblique
  visible band. Fixes: `_sample_corner_depth` (a corner outside the frame is
  NaN instead of a wrapped slice, the 65535/zero sentinels are dropped) and
  the fallback deprojects undistorted corners. `docs/WRIST_DEPTH_AUDIT.md`
  records the findings and the next experiment; the P3 bound stays unmet and
  the wrist metric Unverified. Top-primary stands.
- Calibrated wrist chain P3 re-test (2026-12-03): with the calibrated chain
  active (A/B shift -40.9/-5.4 mm on the same pose), the top-vs-wrist tray
  distance is still 52.6 mm at a P3-like pose (24/27 both-view frames, 0 %
  within the 30 mm gate). The board-based held-out validation says the camera
  extrinsic is good (2-7 mm), so the residual is the wrist depth/plane tray
  fit, not the extrinsic. The P3 bound is not met; the next investigation is
  the wrist depth scale/plane fit. Top-primary stands; the wrist metric stays
  Unverified for the tray target. Evidence
  `evidence/kinematic_20261203/retest_20261203/`.

- Calibrated wrist chain applied (2026-12-03): `config/wrist_kinematics_piper_x.yaml`
  holds the working-range kinematic package (fitted joint zeros and link
  lengths) and `config/cell_piper_x.yaml`'s `wrist_camera_left` matrix is the
  paired flange->camera transform. `live_fused_target.py --wrist-kinematics`
  uses the calibrated chain for the wrist FK only; the system planner keeps
  the URDF/touch-point kinematics. The package is empirical (the length
  corrections absorb gravity/deflection and the absolute scale is not
  identifiable from a monocular board), so the chain and the matrix are guard-
  tested as a pair against `evidence/kinematic_20261203/`. The P3 four-capture
  re-test is still pending; the wrist metric stays Unverified until it passes.
## [0.2.0] — 2026-12-03

- Wrist kinematic calibration (2026-12-03): `scripts/kinematic_calibrate.py`
  fits 6 joint zeros, 5 link-length corrections, the flange->camera transform
  and one fixed board pose over fixed-board captures (scipy least squares,
  weak gauge priors, leave-one-out). Seven training poses plus three held-out
  working-range poses: board spread 29.8 -> 1.75 mm (3.21 -> 0.46 deg);
  leave-one-out max 6.73 mm; held-out 4.5 / 2.4 / 7.0 mm versus 26.0 / 18.6 /
  37.1 mm for the nominal model. The fitted length corrections (-34/-37/
  -21 mm) are not plausible URDF errors; they behave like a rigid
  approximation of gravity/deflection, and the absolute scale is not
  identifiable from a monocular board with a free board pose, so the package
  must be applied together. Not applied to the runtime config yet; the P3
  four-capture re-test is the acceptance gate. `docs/KINEMATIC_CALIBRATION.md`
  and `evidence/kinematic_20261203/`.

- Hand-eye recalibration attempt (2026-12-03): four fixed-board poses
  (11x8 / 17 mm, board PnP 0.069-0.105 px). The 4-pose TSAI fails its gates:
  22.75 mm fixed-board base spread / 3.06 deg rotation spread. Pose 3
  (joint1 83.9 deg) is the rotation outlier (dropping it gives 16.5 mm /
  0.70 deg), and the 2026-11-30 tool matrix gives 45.1 mm / 3.94 deg at the
  same poses. The inconsistency is in the arm pose model (runtime FK ~3 deg
  off at the base-rotated pose), not in the board detection or a missing
  tool offset; a single hand-eye transform cannot meet the 15 mm P3 bound.
  Next: kinematic calibration over the working range, or top-primary. The
  tool and its gates remain valid. Evidence `evidence/handeye_20261203/`.

- Wrist hand-eye recalibration tooling (2026-12-03): `scripts/handeye_calibrate.py`
  takes static poses (one wrist frame + measured joints per pose), detects the
  known 11x8 / 17 mm board with `findChessboardCornersSB`, solves the pose with
  IPPE, and runs `cv2.calibrateHandEye` (TSAI) with the runtime kinematics and
  the wrist intrinsics. It reports the fixed-board spread and the camera-axis
  tilt gates. `docs/HANDEYE_RECALIBRATION.md` documents the supervised
  procedure and the P3 re-test. A synthetic test recovers a known
  flange->camera transform to < 1 mm / 0.5 deg; the board detection was
  validated on the 2026-11-30 wrist board image (0.085 px reprojection). The
  recalibration capture is pending; the top-primary decision and the
  Unverified wrist metric stand until it is done.

- P3 analysis correction (2026-12-03): the four captures each carried a
  different arm pose (joint1 18-51 deg, joint6 16 to -75 deg) as well as a
  different tray pose. Fitting `wrist - top = offset + k * (top - camera)`
  over the 119 paired frames leaves 23.3 mm (offset only), 20.2 mm (offset +
  radial depth scale, k = 0.075) and 20.4 mm (radial scale + tool-matrix
  translation) median residual, so the disagreement is not a depth scale or
  a constant chain offset. It varies with the arm pose, i.e. a hand-eye/FK
  calibration error and/or a view-dependent wrist plane-fit bias. P3's fix is
  a proper hand-eye recalibration (known board, TSAI, several arm poses).
  The top-primary decision stands; the wrist metric is Unverified.


- Two-view metric at four tray poses (2026-12-03): one hand-guided arm pose,
  four operator-placed tray poses, camera-only. Top-vs-wrist distance medians
  52.2 / 21.1 / 51.3 / 35.8 mm, so the P3 15 mm bound is not met; dy is
  consistently positive (+16 to +52 mm) and dx changes sign, pointing to a
  chain/hand-eye offset plus a view-dependent component. The 30 mm fusion
  gate rejected two poses, passed one at 42 % and passed one at 100 % (which
  would blend a 21 mm-biased wrist at 0.7). Moving-target servo therefore
  stays top-primary until the wrist metric is corrected; the wrist metric is
  Unverified at these poses. Evidence `evidence/two_view_20261203/`.

- Two-view agreement logging and metric (2026-12-03): the live producer
  accepts `--view-log` and writes one JSONL record per frame with the top and
  wrist observations (pose, yaw, depth, sigma) or the rejection reason, before
  fusion and before the wrist long-axis alignment. `scripts/eval_two_view.py`
  pairs the views, reports the planar/yaw disagreement overall and per joint
  pose (a > 5 deg joint change starts a new group), the signed cell-frame
  dx/dy, the 30 mm/15 deg fusion gate and the P3 15 mm bound.
  `docs/TWO_VIEW_METRIC.md` documents the 3-5 pose procedure. The log is
  diagnostic only; it does not change the target, fusion or motion path. The
  logging path was smoke-tested on the Orin (2 frames, top accepted, wrist
  rejected with its footprint error). The real 3-5 pose dataset is not
  collected yet.

- Fused top+wrist camera shadow (2026-12-02): after the arm was hand-guided
  in teach to a working pose (no commanded motion), a 10 s run at 10 Hz
  produced 40 measured targets with `top_335l 0.30 / wrist_305 0.70`. The
  settled fused pose was (0.2125, 0.1207 m) / -0.92 deg and the shadow
  prediction error was 3.6 um median / 52 um max at 100 ms; 11 frames were
  fusion-rejected and coasted, and the first three frames locked onto another
  bright object before the wrist prior settled. The teach-enable frame is not
  sent from software; the hand-guide is an operator action. No arm motion was
  commanded.

- Moving-target camera shadow (2026-12-02): a 30 s top-only run at 10 Hz
  caught a hand-moved tray (speed 69.6 mm/s median, 144 p95, 236 max). The
  shadow prediction error at 100 ms was 0.015 mm median / 0.031 p95 /
  0.064 max, versus ~7 mm for a zero-order hold at the same speed; 290/294
  frames were measured, the 4 misses were coasted and bridged, and all 294
  were valid. This is consistency against the next measurement, not an
  independent pose-accuracy claim; no in-motion frame was saved and the fused
  wrist view was not exercised. Camera-only: no arm motion.

- Servo tracker and a 2x faster edge fit (2026-12-02): `servo_tracker.py`
  adds a timestamped constant-velocity Kalman filter over the tray pose
  `[x, y, yaw, vx, vy, omega]`, with yaw handled modulo pi, speed-gated
  prediction and bounded coast/lost. `scripts/eval_tracker.py` runs seg-fit
  over the 4 fps sweep and shows the tracker raises valid targets from 61/81
  to 75/81; a one-frame hold is 1.31 mm median but a 0.5-0.75 s hold reaches
  84 mm, so a control target must be gated on `source_age_s <= 0.25`.
  Prediction at 250/500 ms does not beat holding on this start-stop sweep; the
  10 Hz constant-velocity unit test is the positive case. The known-rectangle
  edge fit was vectorised with an equivalence-tested bilinear grid: 17.4 ->
  2.5 ms, so seg-fit drops from 30.6 to 16.1 ms at imgsz 640 and fits inside a
  20 Hz tick. `live_fused_target.py --tracker shadow` runs the same
  `ShadowTracker` beside the live stream and writes a sidecar JSONL
  (prediction error, filtered pose/velocity, age, coast/valid) without
  changing the published target. First camera-only run on the Orin
  (2026-12-02, 25 top-view targets, static tray): all valid, shadow
  prediction error 1 um median / 6.2 um max at 200 ms, estimated speed
  6.7 mm/s median / 21 mm/s max (measurement noise), no coasting. The arm was
  parked at zero, so the wrist view was rejected and the run used the top view
  only; no arm motion was performed.

- Offline tray-target benchmark and 4-corner labels (2026-12-02): a
  quality-gated label builder turns the known-rectangle sweep fits into a
  YOLO-pose dataset (68 train / 13 val / 9 cross-session test, 640x480), and
  `scripts/eval_track.py` scores the live colour producer, the colour, seg and
  keypoint seeded edge fits, and a YOLO11n-pose 4-corner model on the same
  frames. Scoring is symmetry-invariant in the undistorted top-camera frame.
  Baseline: with its production cell window the live colour producer covers
  58/90 frames and, where it succeeds, has a 12.9 px corner median, a 7.2 deg
  yaw median and an 87 deg yaw p95 (90 deg axis flips); the seeded edge fits
  reach 0.56-0.66 px median; the 640 full-frame keypoint model is 100 %
  covered at 9 ms but 4.6 px median and 16 px p95, so the P1 exit criterion
  (<= 1 px median, <= 2 px p95) is not met. A second iteration added a
  fixed-scale ROI-crop dataset and a crop-trained model (`keypoint-crop`,
  5.01 px median / 19.35 px p95) and refuted the resolution hypothesis: the
  limit is the tray's low-contrast outer rim plus 68 training frames, not the
  object's pixel size. The control target therefore stays seg mask + known-
  rectangle edge fit; keypoints remain a coarse seed/tracker. No camera, arm
  or DDS was used; every number is offline and no hardware validation is
  claimed.

- Wrist long-axis vote and live extrinsic (2026-12-02): the wrist yaw is now
  voted from the straight visible tray edges on the cell plane, with the
  frame-border run excluded (a cropped close view previously let the border
  dominate) and the 90 deg ambiguity resolved by the known 86 mm width or by
  the top view's yaw. A visible band shorter than the width no longer flips
  the wrist yaw by 90 deg. The top candidate selection takes an optional
  cell-frame position prior (last fused target, else the wrist view), so a
  same-sized white connector/cable cannot win on the nominal footprint alone.
  `scripts/live_fused_target.py --state-every N` re-reads the measured joints
  every N frames and recomputes the eye-in-hand wrist pose, so the fusion
  tracks a moving arm instead of freezing the extrinsic at startup; a stale
  gateway state is rejected. 16 servo/2 live-script tests; full suite 278
  passed, 2 skipped; repo gate green. No contract change.

- Live servo stream hardening (2026-12-02): `live_fused_target.py`
  **Fixed**: a wrist plane-rect outlier can flip the yaw by ~90 deg or move the
  position by tens of mm, so `--max-target-jump-mm` / `--max-target-yaw-jump-deg`
  (long-axis yaw mod 180) drop the frame and keep the last accepted target; a
  SIGTERM handler unwinds through `finally`, starts the pipelines inside the
  `try` and stops each pipeline defensively, because a SIGTERM previously left
  the UVC interface wedged until a physical replug. Add
  `scripts/reset_orbbec_usb.sh`, which toggles each Orbbec device's `authorized`
  flag to force USB re-enumeration (root; fallback after SIGKILL/power loss).
  Camera-only; no motion.

- Clock quality registry (2026-12-02): `jcheng_perception_core/clock_quality.py`
  adds the three clock domains (robot / external-affine / receipt-only), the
  four timestamp quality levels (unknown / receipt-estimated / affine-mapped /
  local-qualified), an affine mapping with drift and residual uncertainty, and
  a `ClockRegistry` that rejects unknown clocks, missing capture time and
  over-budget uncertainty/drift instead of clamping. A mapped stamp never
  self-promotes to local-qualified. `MediaReference` is implemented locally as
  the C4 shape; `docs/TIME_QUALITY.md` also records the C3 observation-mask
  proposal and the decision to keep C4 out of `jcheng-interfaces` until a
  second consumer exists. 17 offline tests; no ROS node, no contract change.

- Hand-eye qualification gate (D18, 2026-12-02): `jcheng_perception_core`
  rejects a `wrist_tf.yaml` that claims `valid`/`deployable` unless it carries
  a qualified record — ≥8 poses, C ≤5 mm/1°, LOO ≤5 mm/1°, reprojection
  ≤1 px, finite/unit transform, qualified intrinsics, qualified clock and a
  `sha256:` evidence receipt. Configs without a claim keep the legacy behavior;
  the Ti5 provisional record cannot become `valid=true`. 7 core tests + 2
  loader tests (skip without `rclpy`); full suite 249 passed, 3 skipped.
  `docs/HANDEYE-QUALIFICATION.md`.
- Servo fusion live fixes (2026-12-02): the tray mask is now a bright
  narrow-band colour test (the brown fixture and tan table no longer pass),
  the top producer selects the contour whose 128 x 86 footprint fits instead
  of the largest blob (a keyboard-like blob is rejected), the wrist uses the
  SDK frame's reported **0.1 mm** depth unit instead of the old 1.0 mm
  assumption, the wrist gains a depth window/footprint/cell gate, and
  `fuse_servo_target` rejects two views that disagree by more than 30 mm / 15
  deg. Live: top-only `(0.3061, 0.2543, 0.017)` m / -16.07 deg; wrist-only
  `(0.2704, 0.0086, 0.0614)` m / -15.08 deg; the pair is rejected (about
  0.25 m apart), so the dual-camera path still needs the wrist camera over the
  same tray. No motion. Evidence updated in
  `evidence/servo_fusion_20261202/`.

- Dual-camera servo target (2026-12-02): `config/servo_fusion.yaml` registers the
  top Gemini 335L (external) and the left Gemini 305 (wrist) with their
  intrinsics, and `config/cell_piper_x_wrist_depth.yaml` adds the wrist
  registered-depth source (`D2C_SW`, serial `CV2F861000LH`; scale Unverified).
  `jcheng_perception_core.servo_observation` produces cell-frame
  `TargetObservation`s from a top colour frame (plane homography) and a wrist
  colour+depth frame (depth back-projection with a plane fallback), and
  `scripts/live_fused_target.py` opens both cameras by serial, reads a
  stationary state/read-only gateway state, fuses with `fuse_observations` and
  writes a `servo_target.v1` JSON for the system dry-run. Status: **Partially
  verified** (synthetic geometry/fusion tests; live wrist depth scale and the
  top/wrist chain gap are unverified). Camera-only; no arm motion. A live
  bring-up opened both serials and wrote top-only targets, but the tray was
  leaning and the wrist camera did not see it at the teach pose; the
  dual-camera path remains unexercised. Evidence:
  `evidence/servo_fusion_20261202/`. Docs: `docs/SERVO_TARGET.md`.

- Place-slot measurement from a seated tray (2026-12-01): `scripts/slot_target.py`
  fits the near black rim at 4.8 mm and the seated tray's long/far top-face
  edges at 17 mm, then applies the known 128 x 86 mm pocket. The 2026-12-01
  result is centre `(0.19908, 0.00044)` m, yaw `0.973 deg` (line RMS
  0.53–0.84 mm), which is +6.9 / +14.1 mm from the old four-corner touch fit.
  A fresh empty-fixture capture shows the black base had not moved at the
  pixel level. The CLI is ROS-free, fail-closed (inliers, RMS, size and centre
  gates) and emits the `slot_measurement.v1` payload consumed by
  `jcheng-system`'s `grasp_mve.py --place-target`. Status: **Partially
  verified** (one seated image, no repeatability). Evidence:
  `evidence/slot_target_20261201/`; docs: `docs/SLOT_TARGET.md`. The capture
  path is the Orbbec SDK by serial; the `box_target.py`/`cell_target.py`
  help now warns that the two-Orbbec host can expose the 335L colour as a BA81
  raw node (`/dev/video10`) and that the cell chain uses the SDK capture plus
  `--image`.

- Depth target ROS node (2026-12-01): `scripts/depth_target_node.py` is a
  thin rclpy wrapper around `jcheng_perception_core.depth_target`. It owns
  the Orin Gemini 335L (`D2C_SW`), measures at 1-5 Hz (default 2 Hz with a
  2x depth downsample; the full-res label loop is ~1.1 s/frame) and
  publishes the CLI payload as `std_msgs/String` JSON on
  `/perception/cell_target` (domain 42, best effort depth 1). `stamp` is the
  frame capture time; `processed_at` and `source.processing_ms` are
  separate. Live on the Orin: 20 frames at 2.0 Hz, yaw std 0.40 deg on the
  board, a full 1661-byte payload received over DDS. `deploy/orin/` carries
  the run script and a manual systemd unit; the JSON transport is temporary
  until a `CellTarget` message is contracted. No arm motion. Evidence:
  `evidence/depth_target_node_20261201/`.

- Depth top-face yaw refinement (2026-12-01): `detect_depth_target` now
  refines the min-area rectangle's yaw with a RANSAC line on the object's
  visible vertical side wall (`side_wall`), falling back to total-least-squares
  lines on the top-band outline (`top_edge`) and then to the seed rectangle
  (`seed`). The centre/extents are re-measured from symmetric 0.2 % quantiles
  along the refined axes, and the top band carries a RANSAC plane-fit
  diagnostic (`top_plane`). On the translucent lidded box the 10-frame yaw
  std drops from 2.08 deg (range 6.4 deg) to **0.24 deg** (range 0.61 deg),
  with the mean at 10.27 deg, 0.2 deg from the colour known-rectangle yaw;
  centre repeatability is 0.59 / 0.66 mm in x/y. The opaque board keeps the
  seed path (0.41 deg). The CLI payload adds `yaw_source`, `wall_span_mm`,
  `wall_rms_mm`, `edge_sides`, `top_plane`, and reports `stamp` from the
  capture meta with a separate `processed_at`. No arm motion. Evidence:
  `evidence/depth_topface_20261201/`; docs: `docs/DEPTH_TARGET.md`.

- Reagent-tray depth limit (2026-12-01): the 128 x 86 mm white translucent
  compartment tray was placed in the cell and captured over 10 frames. Its
  top is transparent in the depth band: the detector returns the internal
  compartment grid (~54 x 39 mm at 17.7 mm) or the neighbouring black
  fixture, and the tray-ROI 10-frame yaw std is **33 deg** (footprint
  53-92 mm, height 14-42 mm). It is **not** a usable depth top-face target.
  The colour known-rectangle measures the outer rectangle at
  `(0.3482, -0.0052)` m, yaw `2.05 deg` (edge RMS 0.66 mm, reprojection
  0.30 px); the depth-vs-colour difference is 25/32 mm and 1.8 deg, but the
  depth side is unstable and measures the grid, not the outer rim. The MVE's
  depth gate correctly rejects the tray payload (width < 50 mm); the colour
  target plans the seven pick/place segments. The translucent lidded box
  remains the usable depth target (0.24 deg). No arm motion. Evidence:
  `evidence/depth_tray_20261201/`.

- Depth board check (2026-12-01): an 11 x 8 board with 17 mm squares (the
  recorded calibration board, 9 mm thick) on the table lands at cell
  `z = 9.1 mm` through the registered `cell -> camera` edge, and the aligned
  depth measures it 9.01 mm thick after the 0.8446 multiplier — within
  0.01 mm of the caliper value. The scale from the thickness (9.0 / 10.67) is
  0.8435, 0.12 % from the table-plane value 0.8445, and the same ~1.19
  measured/predicted plane ratio appears on the board and on the table. A
  14 mm square-size hypothesis would float the flat board 89 mm above the
  table and is rejected. On the opaque board the depth detector matches the
  independent chessboard PnP to 0.3 mm in x, 0.5 deg in yaw and 1.1 mm in
  height. The depth stream, not the cell chain, is the outlier; the
  multiplier's root cause is still unknown. No arm motion. Evidence:
  `evidence/depth_board_check_20261201/`.

- Depth target from the top Gemini 335L (2026-12-01): the ROS-free
  `jcheng_perception_core.depth_target` back-projects a D2C-registered depth
  frame, checks the table plane, clusters the objects that touch the table
  and returns the top-face rectangle in the cell frame. `scripts/depth_capture.py`
  captures the aligned stream on the Orin (pyorbbecsdk2 2.0.18 / Orbbec SDK
  2.7.6, 640x480 Y16 + MJPG, `D2C_SW`) and `scripts/depth_target.py` runs the
  measurement offline with a `CellTarget`-shaped JSON. The SDK's 1.0 mm unit
  is ~18 % long against the registered cell geometry, so the depth source
  profile pins a cell-consistent multiplier 0.8446 (10 frames: table mean
  z 0.0 mm, plane RMS 0.9 mm, tilt 0.67 deg, scale std 9e-6). Synthetic
  scenes recover an opaque 128 x 86 mm box to 0.4 mm / 0.01 deg / 0.6 mm
  height. Live 10-frame repeatability on a translucent lidded box is 2.3 mm
  p95 in x/y, 0.4 mm in height and 2 deg in yaw; the depth and colour
  rectangles differ by 23 mm in y on that box, so no absolute-accuracy claim
  is made. No arm motion. Evidence: `evidence/depth_target_20261201/`;
  docs: `docs/DEPTH_TARGET.md`.

- Whole-table tray search (2026-12-01): `scripts/box_target.py` can now run
  without an operator seed (`--expected` omitted). It rectifies the cell plane
  into a 1 mm/px bird's-eye view, correlates a bank of rotated **filled**
  128 x 86 mm tray footprints, filters bright candidates, sweeps the seed yaw
  by +-10/20/30 deg and refines each survivor with the known-rectangle edge
  fit. The search-level gates require a worst edge RMS <= 1.5 mm and at least
  30 inliers per edge, and the highest filled-footprint score wins; a 15:2x
  check rejected a 2.40 mm table false positive this way. On the 2026-12-01
  frames it recovered the recorded pose `(0.20741, 0.12857)` m, yaw 0.67 deg,
  worst edge RMS 0.74 mm; the 14:44 live placement
  `(0.24856, 0.21460)` m, yaw -5.00 deg; the moved 15:12 placement
  `(0.203574, 0.101732)` m, yaw -1.035 deg, edge RMS 0.50 mm, in 2.18 s; and
  the 15:2x placement `(0.204426, 0.101846)` m, yaw -1.028 deg, edge RMS
  0.55 mm. The seeded mode is unchanged. This lets the pick/place chain target
  the tray wherever it was placed; the MVE target parser is unchanged and the
  system dry-run planned the seven segments from the moved target. No arm
  motion. Evidence: `evidence/box_detector_20261201_live/`.
- Known-rectangle tray detector (2026-12-01): ROS-free
  `jcheng_perception_core.known_rectangle` refines an operator-supplied
  128 x 86 mm tray pose from the two top-face edges that border the table,
  intersects them and applies the known dimensions. The `scripts/box_target.py`
  CLI undistorts a top-camera image (file or `/dev/video6`) and emits a JSON
  compatible with `jcheng_system_core.transport.CellTarget`. The seed is part
  of the contract: results that move more than 20 mm / 6 deg from the seed,
  edges that are not straight, or low-contrast edges are rejected rather than
  returned. On the 2026-12-01 recorded frame the detector reproduces the
  measured pose at cell `(0.2099, 0.1288)` m, yaw 1.48 deg, worst edge RMS
  0.99 mm and 0.285 px reprojection; the source evidence bounds the absolute
  uncertainty to about +/-3 mm / +/-1.5 deg. The original bundle used no live
  camera; the later live-camera checks are in
  `evidence/box_detector_20261201_live/` (camera only, no arm motion).
  Evidence: `evidence/box_detector_20261201/`.
- Planar cell-target solver (2026-11-30): new ROS-free
  `jcheng_perception_core.target_pose` and `scripts/cell_target.py` report an
  11x8 / 17 mm chessboard centre in the `cell` frame from the top camera,
  using `config/cell_piper_x.yaml` and the measured top intrinsics/extrinsics.
  Two recorded images place the board 76.5 mm apart in x and the moved board
  agrees with the independent top-camera PnP to **1.5 mm** (5 mm gate); a
  10-frame live run repeats to p95 0.087 mm, which is a static repeatability
  floor, not an independent-sample estimate. The recorded
  `board.centre_cell_m` was corrected from 0.41 m to 0.3845 m (the 85 mm
  long-axis offset had been mixed into x) and `tests/test_cell_evidence.py`
  now derives the centre from the recorded geometry. Evidence:
  `evidence/cell_target_20261130/`. No arm command was sent.
- Domain-42 uplink relay (2026-11-30): new ROS-free
  `jcheng_perception_core.relay` config parser and the `jcheng_perception_relay`
  Jazzy package (`uplink_relay`), which copies
  `/perception/uplink/<camera_id>/image_compressed` from the perception domain
  (0) to the capability domain 42 with two `rclpy` contexts in one process. The
  frames are forwarded byte-for-byte with the capture `header.stamp` intact; no
  decode, re-encode, re-stamp, TF, fused target or motion publication. The sink
  domain must be 42 and may not equal the source; validation happens before any
  DDS context is created. 7 ROS-free config tests and 3 local Jazzy two-context
  tests (source domain 91 -> 42) pass; the real Pi/laptop topology,
  CycloneDDS discovery and a systemd unit are not deployed, so deployment is
  Unverified.
- Wrist hand-eye (2026-11-30): TSAI `flange_link -> camera` from a
  preview-gated 7-waypoint adapter trajectory (29.7 s, j4 15.7-32.0°, j5
  -10.1-18.0° pitch, j6 fixed 12°). 225 board detections over the run
  (0.09 px median reprojection) map the fixed board to one `base_link` pose
  with 3.12 mm max / 1.28 mm RMS translation spread and 0.54° rotation spread;
  TSAI/PARK/HORAUD/DANIILIDIS agree within 1 mm and leave-one-segment-out
  varies by at most 1 mm. The measured optical axis is **25.5°** from the
  flange z axis, not the nominal 30° mount. Recorded as
  `tools.wrist_camera_left` (`Partially verified`; absolute translation is not
  cross-validated — the top-camera and wrist chains differ by (28, 11, 41) mm
  in board position, a world-anchor gap, and the board moved between sessions).
  A first 5-pose / ~15° attempt was rejected by OpenCV TSAI
  (`Not enough informative motions`) and returned identity; a plan with 12°
  j4/j5 steps was also too small. Evidence:
  `evidence/calibration_20261130_cell_frame/`.
- Cell frame correction (2026-11-30): the cell origin is the **base front
  edge centre** (front edge to `base_link` 56 mm); `T_cell_base` x=-0.056,
  z=+0.01058. Four hand-guided touch points give fit RMS 4.7 mm, in-sample
  max 6.19 mm and leave-one-out max 8.83 mm (`Partially verified`; the
  proposed 5 mm max is exceeded). The TCP is the measured **150 mm** full
  flange-to-fingertip offset; 53.53 mm is the finger length only. The
  top-camera board is centred on the arm/camera centreline and the bracket has
  no lateral offset, so `T_cell_cam` y=0 (PnP -3.7 mm); the rotation and
  residuals are unchanged. The wrist camera is at the wrist, nominally 30°
  down; its hand-eye was still uncalibrated at this point (calibrated later,
  see above; measured 25.5°). Records now name the Orin capture host by role;
  no account or address is recorded in the tree.
- Wrist camera intrinsics (2026-11-30): 36 accepted views of the 11x8 / 17 mm
  board on the Gemini 305 `CV2F861000LH` (`/dev/video14`, 640x480 MJPG);
  `fx=369.732 / fy=369.880`, reprojection RMS 0.117 px, and free/fixed-
  principal-point solves agree within 0.6%. Two flat/static attempts were
  rejected (the free plane solve gave `fx=185.5`); a third capture returned no
  frames because the operator-side capture service held the device, which then
  exited cleanly with `connected:false`, `episodes:0`. The wrist hand-eye
  `T_ee_cam` was not calibrated in that step (calibrated later, see above).
  Evidence:
  `evidence/calibration_20261130_cell_frame/wrist_intrinsics_result.json`.
- Measured cell frame (2026-11-30): `config/cell_piper_x.yaml` records
  `cell -> base_link` (10.58 mm base spacer, `Unverified`) and
  `cell -> camera_color_optical_frame` from one flat 11x8 / 17 mm chessboard
  pose (reprojection RMS 0.204 px, board-plane RMS 0.293 mm, 4-fold held-out
  max 0.577 mm, `Partially verified`), plus `tools.tcp_left` (flange to
  fingertip 53.53 mm; the physical gripper is not the URDF
  `piper_x_with_gripper`, `Unverified`). The registry gains a `tools[]`
  section for offsets on dynamic frames: tools are validated and evidence-
  checked but never composed into the cell tree. Evidence:
  `evidence/calibration_20261130_cell_frame/`. No CAN frame was sent; the
  follower was disabled and outside the URDF command envelope. 5 new tests.
- Cell/world frame scaffold (2026-11-29): new ROS-free
  `jcheng_perception_core.cell_frame` registry and `scripts/cell_frame.py`
  CLI (`validate`, `compose`, `selftest`), plus
  `config/cell_piper_x.example.yaml` and `docs/CELL_FRAME.md`. The registry
  validates row-major 4x4 measured edges (orthonormal rotation, determinant
  +1, required method/date/residual/evidence, one parent per child, acyclic),
  composes `cell -> base_link -> top_optical/tcp_left`, and refuses to compose
  a template with no measured edge. **No calibration was performed**: the
  example stays `basis: unmeasured` with an empty transform list, every
  measurement claim is `Unverified`, and there is no runtime TF publisher,
  DDS, device or motion change. 16 new tests.
- Cell touch-point fit (2026-11-29): new `jcheng_perception_core.cell_fit`
  (Kabsch/SVD with a reflection guard) and `scripts/cell_frame.py fit-touch`.
  It rejects fewer than three or collinear points, scores a hold-out set and,
  only when a hold-out exists, emits a `Partially verified` YAML edge for
  `config/cell_piper_x.yaml`. `rotation_rms_deg` is an angular proxy derived
  from point residuals, not a measured orientation residual. Adds the evidence
  bundle template under `docs/templates/cell_frame_evidence/` (README, example
  input, summary). No hardware measurement; 10 new tests.
- Documentation sync (2026-11-30): the suite on `main` is 142 ROS-free tests
  (26 detector incl. the advisor backend, 22 systemd deploy, 17 tracking/fusion,
  16 ore scene, remainder geometry/config/watchdog/status). README, ROADMAP and
  ACCEPTANCE now record the systemd split stack (#10, merged 2026-11-30), the
  Jazzy host default with a Humble Pi edge, the advisor client status
  (offline + smoke only, **not deployed**) and the explicit v0.2.0 contract
  waiver. No code, evidence or claim change.
- Kernel socket buffers and the perception hold (2026-11-25): add
  `deploy/systemd/90-cyclonedds-rmem.conf` (4 MB/1 MB, applied by the installer
  with `sysctl --system`). The CycloneDDS XML `SocketReceiveBufferSize` is
  rejected by 0.10.4 (`rcl node's rmw handle is invalid`) and was reverted.
  With the 4/3 uplink and the jcheng-ops pose hold
  (`/run/armpi-ops/hold-pose`), a 4.5 min window had **0 ingress stalls** and
  the load fell from 16.2 to ~10.7 (baseline 4/4 per 10 min); a longer window
  is still pending.
- Load-reduction A/B (2026-11-25), aborted by a Pi wedge: D435i 6 fps is not
  viable on this camera (color stayed at 0.9-4.2 Hz with frame timeouts;
  reverted to 15 fps). Ingress `max_uplink_fps` 15/12 -> 4/3 is kept (wrist
  ingress CPU 35-43 % -> 23 %, external 48 % -> 43 %). Stopping
  `armpi-gateway-pose` drops load to ~3 but conflicts with the jcheng-ops
  `armpi-ops-health` restart policy. `net.core.rmem_max` is 208 KB; a 4 MB
  `SocketReceiveBufferSize` test coincided with load 18.9 and SSH banner
  timeouts, and the hardware watchdog rebooted the Pi (first real firing); a
  second wedge left it unreachable pending a power cycle. The CycloneDDS XML
  was not deployed. See `evidence/hardware_20261125_load_ab/`.
- Systemd-stack fixed-point acceptance (2026-11-25): with all five units
  active, the 60 mm tag gave raw cross-view 13.33 (depth) / 10.44 mm (PnP);
  with the deployed `view_bias` external offset the production depth path was
  3.32 mm PASS while the PnP diagnostic was 5.50 mm. After moving the tag to a
  flatter position (~0.47 m), run 2 gave raw 12.06/9.82 mm and **depth 4.75 /
  PnP 4.37 mm, both PASS** under the 5 mm gate. TF was exact for all samples;
  the tag-fusion reference stays split run 4.
- Combined perception status: a user timer runs
  `jcheng-perception-status.py` every 60 s, reads the robot target + five units
  over SSH plus the laptop GPU/watchdog and both alert files, writes
  `~/.local/state/jcheng-perception/status.{json,txt}` and classifies `overall`
  as `ok` / `degraded` / `robot_unreachable`. Verified 2026-11-25: the timer
  refreshed after 54 s and the status showed 6 robot + 2 laptop units, all
  active. Any unit with `NRestarts >= 5` in the current boot (thrashing) or an
  alert younger than 1 h marks the status `degraded` and is listed under
  `WARN`; the current ext 9 / wrist 7 restarts therefore show as `degraded`
  while the units remain active.
- Laptop GPU detector user unit: `deploy/systemd/laptop/` installs
  `jcheng-perception-gpu.service` (+ `OnFailure` alert) with the verified
  `/opt/jcheng/models/yolov8s.pt`, a persistent CycloneDDS XML and the
  two-camera `gpu_laptop.yaml`, using `Restart=always` and a 10-start/300 s
  budget. Verified 2026-11-25: `detector loaded`, robot
  `/perception/status` `gpu_alive=true`, stop/start `Result=success`. A
  companion user service `jcheng-perception-gpu-watchdog` covers the known
  DDS reader wedge: one camera frozen for 60 s while another advances, or
  `GpuStatus` absent for 30 s, triggers a restart with a 5/30 min budget and a
  local alert; both cameras frozen is treated as an edge-side outage. Verified
  by SIGSTOP fault injection (34 s detect -> restart -> `detector loaded`).
  A fake `deadcam` config also confirmed the existing 4 s watchdog exits an
  ingress whose camera never produced a first frame.
- Perception preflight and the Aurora depth-degradation finding:
  `scripts/check_models.py` checks the Ultralytics weight paths and loads them,
  `config/gpu_fallback.yaml` runs the stock COCO `yolov8n` for infrastructure
  tests (a 2026-11-25 search of the laptop, vendor source, robot Docker overlay
  and the `ti5robot` workstation found no `ext_yolov8n.pt` /
  `wrist_grasp_pose.pt` and no labelled training set; the validated reference
  is `config/gpu_tag.yaml`), and `scripts/check_camera_rates.py` measures the
  Aurora RGB/depth streams. On 2026-11-25 the wrist ingress saw 7.95 Hz RGB
  but only 2.64 Hz depth after 12 h, and `systemctl restart armpi-vision`
  restored 10.92/10.83 Hz; `docs/DEPLOYMENT.md` records the recovery and the
  6/5 Hz thresholds.
- systemd management for the split stack: `deploy/systemd/` adds one unit per
  process (`jcheng-perception-ingress@d435i_ext`, `@aurora_wrist`,
  `jcheng-perception-fusion`, plus the required `wrist_tf`/`ext_tf`
  publishers) together with `jcheng-perception.target` and an `OnFailure` alert
  template, with host-side `docker exec` wrappers that force CycloneDDS/domain
  0 (merged 2026-11-30 as #10; 22 static deploy tests). Launch `respawn=True` is replaced by `Restart=always` (the 4 s watchdog
  exits 0 on purpose) and `RestartSec=2`; each unit has a finite restart budget
  of 10 starts / 300 s, after which it fails and `alert.sh` writes a journal
  `user.err` entry and
  `/var/lib/jcheng-perception/{last-alert.txt,alerts.log,last-alert-status.txt}`.
  Installer supports `--start`, `--no-enable` and `--uninstall`.
  Verified on the robot 2026-11-25 (units active, stop propagation,
  restart-limit/alert path with a camera-less instance). A real ingress
  watchdog restart was observed (external stall -> exit 0 -> systemd restart
  counter 1 -> `edge ready` 3 s later). Deliberate stops are translated to
  success by a stop marker plus a deferred TERM trap in the wrappers, so they
  do not fire `OnFailure`; exit 1 remains a failure, so the 10/300 s budget and
  alert still work. Stop patterns target the node executable only, so the
  `ros2 run` parent reaps it (no new `<defunct>` entries). Post-install boot
  test 2026-11-25: the target auto-started 5/5; `ext-tf` was SIGKILLed (137) in
  `start_node`'s `~/.stop_ros.sh` window and now waits for `armpi-vision`; the
  external ingress hit the real 10/300 start limit at 10:08:46 and wrote the
  alert (next boot: 9 restarts in 25 min), confirming the budget/alert on a
  real ingress. The laptop GPU node was restarted manually (not yet managed).
- Ore-scene platform pivot (2026-11-28): the ore-scene documents record that the
  ArmPi Ultra platform is `Frozen`; S2, S4, S5, S6 and S8 are re-scoped to the
  PiPER X fixed cell, while S0, S1, S1.5, S3 and S7 stay platform-agnostic. The
  5-DoF S6 assumption is marked ArmPi-specific and must be re-derived for six
  joints. No code, experiment, evidence or claim changes.
- Jazzy default for the host/GPU path (2026-11-28): CI builds all packages in
  `ros:jazzy-ros-base` and keeps a separate Humble build for the Pi edge;
  `deploy/Dockerfile.gpu` now uses the Jazzy base. The Pi 5 edge remains Humble.
  The Jazzy GPU image has not been rebuilt or GPU-verified.
- SAM3 + Qwen advisory detector client (2026-11-26): new `sam3_advisor`
  backend in `jcheng_perception_gpu` that sends a captured frame as base64
  JPEG to the Orin advisory HTTP service and turns only a `JUDGE` reply into a
  `sam3:<prompt>` box. `SKIP`/`NO_MASK` are empty results; transport/protocol
  errors raise `DetectorError`, so the existing camera worker counts a failed
  frame and publishes no fabricated box. Uses the existing bounded queue and
  capture-timestamp contract; no device, DDS domain, depth/TF or motion change.
  Offline unit tests with a fake transport (26 detector tests total) plus a
  two-frame live HTTP smoke over the laptop -> Orin Wi-Fi path (front
  `green soda bottle` score 0.961 in 3.39 s; wrist `bottle` score 0.973 in
  2.24 s). Capacity, 2026-11-27: two cameras at 1 Hz with queue depth 2
  processed only 36/120 (30%) at 0.519 requests/s, p50 4.44 s — plan
  ≤0.2–0.3 Hz per camera or one camera. Deployment in the running perception
  pipeline and hardware validation remain **Unverified**. Docs:
  `docs/ADVISOR.md`.
- Ore scene understanding S0/S1 (2026-11-26): new ROS-free
  `jcheng_perception_scene` package (Ament Python) with a deterministic
  synthetic ore-pile generator, COCO polygon adapter, classical
  watershed/connected-component backends, versioned `jcheng.scene_state.v1`
  records, 2-D adjacency evidence, mask AP/PR/count/latency evaluation and a
  seven-command CLI (`scripts/ore_scene.py`). 16 new tests; 93 total pass;
  selftest covers empty scenes, truncated images and overlapping masks.
  Synthetic test (seed 20261127, 39 scenes / 600 GT): mask AP50 0.368,
  AP50-95 0.211, count MAE 6.51, latency P50 14.4 ms at 640x480. Public
  Mendeley `40_70mm` held-out (8 images / 9,208 GT, CC BY 4.0): AP50 0.043,
  count MAE 793.5 — reported as a domain-gap baseline, not an acceptance
  result. Real-ore accuracy is **Unverified**. No DDS, device, depth, motion,
  model weight or `jcheng-interfaces` change. Evidence:
  `evidence/ore_scene_s1_20261126/`; design: `docs/ORE_SCENE_*.md`,
  `docs/SCENE_REPRESENTATION.md`.
- D435i depth-missing recovery (2026-11-25): a container restart can leave the
  depth unit closed (`uvcvideo -71`) while colour still streams, so the ingress
  exits on `depth=0` until the systemd start limit. Recovery: restart
  `armpi-rs-depth` (its IR warm-up retries), then `reset-failed` and start
  `jcheng-perception-ingress@d435i_ext`. Documented in
  `docs/FAILURE_MODES.md` §4.1; no motion.
- ADR 0004 executed on the robot (2026-11-24): `armpi-ext-cam.service` disabled;
  `armpi-rs-depth.service` now publishes colour plus aligned depth, and the
  config uses `/camera/aligned_depth_to_color/image_raw`. This retires the
  unaligned split UVC/depth topology.
- Split edge for DDS reader isolation: `perception_edge` gained
  `camera_filter`, `publish_targets`, `publish_status` and an ingress watchdog;
  new `perception_fusion` subscribes to the per-camera observation topics and
  publishes targets/status; `split_edge.launch.py` starts one ingress per
  camera plus fusion with respawn. Each ingress exits after 4 s without
  camera-frame/depth progress, so launch restarts a fresh DDS participant
  without touching the other view or fusion state. Static run 4: external 134 +
  wrist 226 continuous observations, cross-view 1.55 mm, fusion max 2.14 /
  p95 1.64 / final 1.96 mm; the external ingress watchdog restarted at 25 s and
  the fusion track survived. Core gained `max_track_speed_mps=0.5` /
  `max_target_distance_m=1.0` safety bounds. Deployment trap: colcon skipped
  reinstalling stale tracking/config by mtime; touch all core/edge sources and
  verify installed files. 77 tests.
- Repeatability check: with the motion gateway stopped and a fresh edge, run
  10 kept the external tag stream continuous for 60 s (267 observations) but
  the wrist depth reader wedged at 7.5 s (26 observations). The motion gateway
  was stopped at 20:57:22, the wrist stopped around 20:57:51 and the gateway
  restarted at 20:58:34, so it was not the trigger. Fused max/p95/final was
  6.36/2.53/0.27 mm and cross-view 2.77 mm while the wrist was present, but the
  full dual-view window is **not repeatable** yet. The remaining blocker is the
  edge wrist-depth DDS reader; the next step is per-camera ingress/participant
  isolation (the aux-gateway CycloneDDS fix stays).
- Gateway root cause and dual-view tag confirmation. The read-only aux gateway
  (8765) did not pass `RMW_IMPLEMENTATION`/`CYCLONEDDS_URI`, so it subscribed to
  the external colour topic with Fast DDS while the camera and edge use
  CycloneDDS; large image samples across RMWs wedged the edge's external RGB
  reader. The run script and `/etc/armpi-gateway/gateway.env` now force
  CycloneDDS (backups in `/home/<user>/armpi-gateway-rwm-20261124/`). The 8766
  motion gateway was an orphan PPID-0 process still consuming the wrist
  pointcloud and blocking Aurora depth; killing it recovered the wrist depth
  reader. Run 9 then delivered the **dual-view** result: 240 external + 195
  wrist tag observations over 60 s, cross-view **3.37 mm**, fused track p95
  **3.78 mm**, final **1.19 mm**, max 10.03 mm (a 12.4 mm view-switch transient
  at t=26.2 s), no 67 mm reference step. The motion gateway was stopped for
  run 9 but its service was active again at the final check; it needs its
  pointcloud subscription/QoS changed or must be stopped during perception.
- Deploy image for the GPU node: `deploy/Dockerfile.gpu` builds a ROS 2 Humble
  image with `/opt/jcheng/venv` (torch 2.9.1+cu128, ultralytics 8.4.216,
  onnxruntime 1.23.2, openvino 2026.4.1, numpy 1.26.4) and the apt
  `python3-opencv` 4.5.4 build that carries ArUco. It deliberately does not
  install `opencv-python`, whose wheel would shadow the ArUco-capable system
  cv2. onnxruntime is 1.23.2, not the host venv's 1.32.0, because the image is
  Python 3.10 and 1.32 requires Python >= 3.11. Built and GPU-verified on
  2026-11-25 with nvidia-container-toolkit 1.20.2 + CDI: `--gpus all` sees the
  RTX 3060, `cuda_available()` is true, and the three perception packages
  build in `/workspace/tag_ws`. Image 14.5 GB. Hardware smoke on 2026-11-25:
  the tag backend ran at 2.94/2.69 ms and the edge reported
  `gpu_alive=true`; a stock `yolov8n.pt` ran at 8.46/8.80 ms steady on the
  RTX 3060 (210 MiB, `nvidia-smi` process check) with `gpu_alive=true`.
  Evidence: `evidence/hardware_20261125_gpu_image/`. The production
  `ext_yolov8n.pt` / `wrist_grasp_pose.pt` models are still absent, so this
  validates the image and backend, not detection quality.
- Diagnostic: recreating a camera's image/depth/CameraInfo subscriptions after
  a 4 s stall did **not** recover the wedged readers. In the test the external
  RGB reader stayed at 5 frames while its depth advanced, and the wrist depth
  reader stayed at 7 while its RGB advanced; three recreations each did not
  help. The wedge is at the DDS participant/reader level, so the watchdog was
  reverted; the Pi runs the committed uplink clock-jump/worker fix only. The
  next step is reader isolation (separate participants/relay) or a
  CycloneDDS version/configuration fix.
- Uplink robustness and a same-distro Humble run. The per-camera uplink rate
  limiter now resets its baseline after a backwards clock jump
  (`uplink_allowed`, 3 new tests), and `UplinkWorker` catches encode/publish
  exceptions so one transient DDS failure cannot silently kill a camera's
  uplink thread; status notes expose `encode_failures`/`rate_limited`. With the
  laptop GPU node running inside the existing `armpi-humble-moveit` image
  (`jcheng-humble-tag`: host network, wired CycloneDDS, `python3-opencv` with
  ArUco, `/workspace/tag_ws` built in Humble), a 60 s tag run kept the edge at
  468 frames and produced a **wrist-only** fused track max 7.30 mm / p95
  4.66 mm — meeting the ~8 mm target numerically, but external tag
  observations were still 0 (external GPU frames stopped at 42 and a 12 s
  check saw no external uplink), so the dual-view confirmation is pending.
  74 tests.
- Reference-point (AprilTag) mode: new GPU `aruco` backend and
  `config/gpu_tag.yaml`. A tag detection carries its centre as the primary
  keypoint (corners follow at lower confidence), so the existing edge keypoint
  path back-projects one physical point instead of the object-dependent bbox
  centre. This removes the 57-67 mm cup difference at the source and turns the
  first cross-view pair step into a millimetre-scale residual (new fusion test
  with a 3 mm residual stays under 5 mm). `scripts/fixed_point_check.py`
  remains the absolute depth/PnP reference; the printed tag curl and the ~4 mm
  depth-vs-PnP bias still bound absolute accuracy. Hardware validation on
  2026-11-24: two-view tag-centre difference 3.77 mm, fixed-point 5 mm gate
  3.67 mm (depth) / 3.07 mm (PnP) after `view_bias.yaml` (raw 15.92/12.79 mm
  FAIL), and no 67 mm first-pair step. The tag run also exposed near-duplicate
  capture stamps; see the velocity min-baseline entry below.
- Velocity min-baseline: `velocity_min_dt_s = 0.10` rejects same-camera
  differences closer than 100 ms. A tag run had 47/191 wrist observations with
  capture dt <= 0; a 1 mm difference over 0.04 s fabricated ~25 mm/s and a
  10 mm extrapolation. The fix makes the tag fused replay 8.3 mm (was 10.7)
  and restores the offline/live agreement for the earlier hardware runs
  (4.63/7.91 mm replay vs 4.63/8.13 mm live). 71 tests. Deployed in `f90b5d5`;
  two external-only tag reruns confirmed 0.4 mm and 1.8 mm after settle, and an
  Aurora driver restart cut wrist depth failures from 365 to 1, but the edge
  intake stalled after ~6 s under Pi load (88 frames), so a dual-view rerun is
  still pending.
- Cross-view bias model and static-track drift fix. The observation model is
  `z_i = x + b_i + m_i + n_i`: the wrist view is the reference and only the
  external relative offset is observable. New `config/view_bias.yaml` carries
  the chain-level correction (+9.9, -1.8, +9.4 mm, 6 mm 1 sigma) from the run-3
  tag and table plane; `Track.view_offset` learns the object-dependent
  bbox-centre residual online from time-matched pairs, including cross-batch
  pairs. Velocity is now only formed from two successive samples of the same
  camera (`update_velocity`, `H = [0|I]`); position updates use
  `velocity_gain = 0`, the initial velocity sigma is 0.25 m/s (was 1.0) and
  publishing/association extrapolation is capped at 0.35 s. Offline replay of
  run-7 observations: worst static-target drift 696 mm recorded / 478 mm with
  the old tracker -> 6.4 mm (cup 4.1, table 4.9, chair 6.4, person 4.4). New
  `scripts/replay_static_drift.py` and 7 tests (65 total). Deployed to the Pi 5
  as `eed1ca9` and statically validated on 2026-11-24: two bounded runs (90 s /
  60 s, no motion) gave worst required-label drift 4.7 mm / 8.1 mm versus
  448-696 mm pre-fix; the first cross-view pair causes a one-time 67 mm
  reference step (documented), run 2 had poor wrist depth matching, and
  absolute position is still a per-view bbox-centre point until a defined
  point/keypoint is used. Evidence: `evidence/hardware_20261124_drift_verify/`.
- Cross-machine real YOLO detection path: installed `rmw_cyclonedds_cpp` on the
  Jazzy laptop and ran the external camera through the Pi 5 edge to a laptop
  RTX 3060 (`yolov8s.pt`). GPU 2.06 fps / 55.2 ms average, 37 frames received,
  0 failed; edge saw 16 detections with the original capture stamp. All were
  dropped at depth matching because the external depth is still the unaligned
  split stream (1280x720 colour vs 640x480 depth). Detection path only; no
  metric observations or motion.
- Clean shutdown: the edge, GPU and synthetic nodes ignore a repeated SIGINT
  during teardown, so `timeout -s INT` no longer prints a `KeyboardInterrupt`
  traceback. The synthetic demo exits with all processes reporting cleanly.
- Measured wrist TF: the invalid z was traced to the vendor `/joint_states`
  being a command cache (joint1 +0.838, joints 2-5 zero) while the bus servos
  read joint1 -0.013, joint2 +0.406, joint3 -1.382, joint4 -1.629 rad. New
  `wrist_tf` polls `/ros_robot_controller/bus_servo/get_state` at 10 Hz,
  parses the live `/robot_description`, composes the validated hand-eye and
  publishes `base_link -> camera_optical_measured`; `cameras.yaml` now uses
  that frame. Pi 5 validation: 1000+ reads, 0 failures; table-plane fit
  z=-0.0836 m vs the -0.0825 m reference (1.1 mm), tilt 1.21 deg, RMS 0.61 mm.
  Single static pose only; not cleared for motion.
- Wrist kinematics (URDF chain/FK, pulse conversion) and config tests — 58
  tests total.
- Pi 5 ARM64 build (4 packages, 27.1 s) and synthetic end-to-end (6.2/6.3 Hz,
  match 0.994, 48 ms, one fused track).
- Wrist Aurora driver rebuilt from the local aarch64 SDK; real RGB/depth stream
  restored (6.7/3.1–6.4 Hz). A real wrist data-path test with a mock blue
  detector emitted `blue_block-001` (FINE, wrist weight 1.0, GPU 0 failures);
  the metric z was invalid at the time (root cause fixed by the measured wrist
  TF entry above), so the result was not used for motion.
- CameraInfo subscription switched to sensor QoS: the vendor Aurora publisher is
  best-effort/volatile, which was incompatible with the previous latched QoS.
- External D435i remains the split UVC-colour + depth-only topology; aligned
  depth is still pending ADR 0004.
- Shadow detector launch/config: a second GPU node reads the same uplink and
  publishes to `/perception/*_shadow`, with its own status topic. Production
  fusion is unaffected.
- Detector backends: Ultralytics, ONNX Runtime (CPU), OpenVINO IR (CPU), OpenCV
  DNN (legacy models) and mock. ONNX Runtime, OpenVINO and Ultralytics CPU were
  installed in an isolated venv and verified on the vendor models:
  `yolov8s.onnx` 197.5 ms, `yolov8s.xml` 126.7 ms, `yolov8s.pt` 1.04 s first
  frame (4 detections each); OBB `yolov8n-obb.pt` also passed.
- `python_executable` launch argument and `scripts/setup_gpu_venv.sh` for
  running the ROS node with a venv runtime; ONNX Runtime and Ultralytics were
  verified in-node (232.8 ms and 154.3 ms steady per frame on CPU).
- CUDA PyTorch installed and verified: `torch 2.9.1+cu128`,
  `torchvision 0.24.1+cu128`, RTX 3060; `yolov8s.pt` 9.0 ms FP32 / 7.4 ms FP16 steady per image,
  ROS node 54.3 ms/frame average. A torch 2.11/NCCL mismatch was resolved by
  pinning the 2.9.1 pair; `RUNTIME=ultralytics-cuda` reproduces it.
- `scripts/check_gpu_backend.py`: ROS-free detector smoke check for every
  backend; reports missing runtime/model explicitly.
- Detector adapter tests (mock, unknown backend, missing model) — 58 tests total.
- ADR 0004: proposed single RealSense owner with aligned depth; documents why
  the currently deployed split UVC-colour + depth-only topology cannot be used
  for metric fusion.

## [0.1.0] — 2026-11-23

Initial distributed-perception implementation.

- Four ROS 2 packages: `jcheng_perception_msgs`, `jcheng_perception_core`,
  `jcheng_perception_edge`, `jcheng_perception_gpu`.
- Pi 5 edge: JPEG uplink with capture timestamps, per-camera depth and TF
  timestamp rings, capture-time matching, depth back-projection, association,
  distance-weighted two-view fusion, constant-velocity Kalman tracking.
- Laptop GPU: asynchronous two-stream YOLO with bounded per-camera queues,
  hot reload, keypoint support and capture-timestamp preservation.
- Measured timings on an x86 Jazzy host: edge callbacks < 1 ms, 10 Hz per
  camera, 99% time-match success, one fused track with both views.
- 53 ROS-free unit tests; four-package colcon build; synthetic end-to-end demo.
- No hardware deployment and no real YOLO model in this repository.

## Version policy

`major` changes a topic/message contract incompatibly; `minor` adds a
capability or camera; `patch` fixes a defect or documentation. The message
package is provisional until promoted to `jcheng-interfaces`.
