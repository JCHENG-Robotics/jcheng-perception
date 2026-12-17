# Acceptance report — jcheng-perception

> Status: **inconclusive** as of 2026-12-06 for the v0.1.0 evidence set;
> the v0.2.0 release candidate reuses it.
> Operator: JerichoCheng. Reviewer: pending.
> Scope: core/synthetic pipeline, Pi 5 build, wrist real data path, wrist TF,
> single-pose table-plane geometry, the cross-machine YOLO detection path,
> ADR 0004 aligned external depth, the split-edge ingress/fusion pipeline, the
> systemd-managed split stack, one 60 s dual-view tag run, the D435i
> depth-recovery procedure, the SAM3 + Qwen advisor client (offline + two-frame
> HTTP smoke), the fixed PiPER X cell frame/TCP/top-camera/wrist calibration,
> the top-camera planar cell-target solver, the domain-42 uplink relay, the
> 2026-12-01 top Gemini 335L depth target (offline + live node), the whole-table
> seedless tray search, the depth top-face yaw refinement, the 2026-12-02
> dual-camera servo producer (top-only live shadow), the offline tracker and
> tray-corner benchmark, the D18 hand-eye gate, the R5 clock-quality registry
> and the offline ore-scene S0/S1 pipeline. The 2026-12-03 additions are the
> wrist depth audit and tray-plane fix, the three-pose wrist re-capture (a
> negative result), the j4-band kinematic package extension, the operator
> camera-preview retirement and the JCR-MMR-002 bottle-brand documentation/AGPL
> boundary (docs/config only). The 2026-12-04/05 additions are the midline-
> anchored slot fit (target `(0.19905, 0.00248)` m, yaw `0.973°`), the classical
> wrist tray/slot corner detection and edge-fit refinement, the labelme
> tray-pose chain and pose dataset (same-session val only), and the offline
> five-point alignment, 100 mm placement gate, side-camera seating check and
> pre-insert measure/correct loop.
> Synthetic and partial hardware gates pass, including one dual-view run, a
> single-board cell-target check, the 2026-12-01 depth board/box checks and the
> 2026-12-02 camera-only servo shadow runs. The
> full dual-view window is not repeatable, the cell frame misses its proposed
> 5 mm hold-out gate, the translucent reagent tray is not measurable in the
> depth band, the fused top+wrist servo path has not run on hardware, the
> 2026-12-03 wrist re-capture worsens the two-view residual (59-69 mm) and the
> P3 15 mm bound stays unmet, multi-pose accuracy and motion integration have
> not run, and the
> advisor client and relay are not deployed in the pipeline, so this is not a
> metric perception acceptance.
> No motion command was sent by this repository; the wrist hand-eye used a
> supervised adapter trajectory, and the cell/TCP/top-camera and depth work was
> hand-guided or static.

## Offline retention observer (2026-12-07)

The [2026-12-06 evidence](evidence/20261206_retention_observer/README.md) records 28 local synthetic tests passing (21 feature-window and 7 generated-marker tests). No real objects, camera acquisition or robot session were evaluated.

## Progress through 2026-12-10

No runtime or evidence change since the 2026-12-07 sync; the `JCR-MMR-002`
rename (#89) is config/docs only. The unit gate re-ran on 2026-12-10: **412
passed, 2 skipped** (the two skips need `rclpy`; the ArUco tests skip only when
`cv2.aruco.detectMarkers` is unavailable). The retention observer remains
synthetic-only and slip accuracy is **Unverified**; motion, navigation and
drift evidence is unchanged and still not claimed.

## Progress through 2026-12-17

The draft offline seat-witness report builder ([#92](https://github.com/JCHENG-Robotics/jcheng-perception/pull/92), 2026-12-17) adds `scripts/seat_witness.py`, `docs/SEAT_WITNESS.md`, synthetic fixtures and `tests/test_seat_witness.py`. It classifies observation JSON into `seated`, `edge_only`, `lateral_aligned_not_vertical`, `slipped_after_release` or `unknown`, and returns `unknown` for missing side view, conflicting observations or unfrozen tolerances. Offline only: no camera, robot or DDS access and no result claim. The ROS-free suite re-ran on 2026-12-17: **420 passed, 2 skipped** (the two skips need `rclpy`).

## 1. Gates

| Gate | Command | Level | Result | Evidence |
|---|---|---|---|---|
| Unit tests | `python3 -m pytest tests -q` | L1 | pass (420 passed, 2 skipped, 2026-12-17) | `tests/` |
| Seat witness draft builder (synthetic) | `python3 -m pytest tests/test_seat_witness.py -q` | L1 | pass (8 tests, 2026-12-17) | `tests/test_seat_witness.py`; `tests/fixtures/seat_witness/` |
| Systemd deploy checks | `python3 -m pytest tests/test_systemd_deploy.py -q` | L0 | pass (22 static tests) | `tests/test_systemd_deploy.py` |
| Domain-42 relay tests | `python3 -m pytest ros2_ws/src/jcheng_perception_relay/test -q` | L1 (local Jazzy) | pass (3 tests) | `docs/RELAY.md` |
| Cell-frame registry/fit tests | `python3 -m pytest tests/test_cell_frame.py tests/test_cell_fit.py tests/test_cell_evidence.py -q` | L1 | pass | `tests/`; `evidence/calibration_20261130_cell_frame/` |
| Cell frame measurement | `python3 scripts/cell_frame.py validate` + `fit-touch` on the 4-point bundle | L5 (single session) | **partially verified** — fit RMS 4.7 mm, in-sample max 6.19 mm, leave-one-out max 8.83 mm; the proposed 5 mm gate is missed | `config/cell_piper_x.yaml`; `evidence/calibration_20261130_cell_frame/README.md` |
| Top-camera extrinsic/intrinsics | chessboard PnP, one flat pose | L5 (single pose) | **partially verified** — 0.204 px reprojection, 0.293 mm board-plane RMS, 0.577 mm held-out max; intrinsics RMS 0.164 px | `evidence/calibration_20261130_cell_frame/top_*_result.json` |
| Wrist intrinsics and hand-eye | 36-board-view intrinsics + TSAI 7-waypoint adapter trajectory | L5 (single session) | **partially verified** — intrinsics RMS 0.117 px; hand-eye 3.12 mm max / 1.28 mm RMS spread, 0.54°; measured optical axis 25.5° | `evidence/calibration_20261130_cell_frame/wrist_intrinsics_result.json`, `handeye_result.json` |
| Planar cell target | `python3 scripts/cell_target.py --image ...` + 10-frame live run | L5 (single board, static) | pass — 1.5 mm vs independent top PnP (5 mm gate); live p95 0.087 mm repeatability floor | `evidence/cell_target_20261130/` |
| Depth board check | 17 mm board, aligned depth + cell chain | L5 (single static board) | pass — cell z 9.1 mm; thickness 9.01 mm vs caliper; depth vs chessboard PnP 0.3 mm x / 0.5 deg yaw / 1.1 mm height | `evidence/depth_board_check_20261201/` |
| Depth target (opaque box) | `scripts/depth_target.py` + 10 live frames | L5 (single static pose) | partial — synthetic 0.4 mm / 0.01 deg / 0.6 mm; live 2.3 mm p95 x/y, 0.4 mm height, 2 deg yaw; depth/colour differ 23 mm in y on the box, so no absolute-accuracy claim | `evidence/depth_target_20261201/` |
| Depth top-face yaw | side-wall RANSAC line | L5 (10 frames) | pass — yaw std 2.08 → 0.24 deg on the translucent box; 0.41 deg on the opaque board via the seed path | `evidence/depth_topface_20261201/` |
| Whole-table tray search | `scripts/box_target.py` without `--expected` | L5 (recorded + live frames) | pass — recovered the recorded pose, worst edge RMS 0.74 mm; a 2.40 mm table false positive was rejected | `evidence/box_detector_20261201_live/` |
| Depth target ROS node | 2 Hz node, domain 42 | L5 (live on the Orin) | pass — 20 frames at 2.0 Hz, yaw std 0.40 deg, 1661-byte payload received over DDS | `evidence/depth_target_node_20261201/` |
| Translucent tray depth | depth payload + MVE size gate | L5 (single tray) | **limitation** — the transparent top returns the internal compartment grid; the MVE size gate rejects it and the colour path is used | `docs/DEPTH_TARGET.md`; system `deploy/piper-cell/evidence/20261201_depth_target_dry_run/` |
| Seated-tray place slot | `scripts/slot_target.py` on the seated-tray capture | L5 (single seated image) | **partially verified** — slot `(0.19905, 0.00248)` m, yaw `0.973°`, rim 4.8 mm; the empty fixture was unchanged at the pixel level ~45 min later | `docs/SLOT_TARGET.md`; `evidence/slot_target_20261201/` |
| Dual-camera servo producer | `scripts/live_fused_target.py`, camera-only | L5 (top-only shadow) | **partially verified** — 25 top-view targets at 5 Hz, all measured/valid, no coast; the fused top+wrist path was not exercised (wrist rejected with the arm at zero) | `evidence/servo_fusion_20261202/`; `evidence/servo_shadow_20261202/` |
| Moving-target shadow | 30 s top-only at 10 Hz, hand-moved tray | L5 (camera only) | pass — 290/294 measured, 4 coasted, all valid; 100 ms shadow prediction error 0.015 / 0.031 / 0.064 mm (median/p95/max) vs ~7 mm zero-order hold; no in-motion frame saved | `evidence/servo_shadow_20261202/`; `docs/SERVO_TRACKER.md` |
| Tray-corner benchmark | `scripts/eval_track.py` on 90 labelled frames | L1 (offline) | pass with a **negative** result — full-frame keypoints 4.64 px median / 16.18 px p95, ROI-crop 5.01 / 19.35, both above the 1 px P1 criterion; seg + known-rectangle edge fit stays the pose source (0.62 px) | `evidence/eval_track_20261202/` |
| D18 hand-eye qualification gate | `tests/test_handeye_qualification.py` | L1 | pass — a `valid`/`deployable` claim requires ≥8 poses, C/LOO ≤5 mm/1°, reprojection ≤1 px, qualified intrinsics/clock and an evidence receipt; no claim is promoted | `docs/HANDEYE-QUALIFICATION.md` |
| R5 clock-domain/quality registry | `tests/test_clock_quality.py` | L1 | pass — three domains, four quality levels, affine mapping with drift/residual, fail-closed unknown-clock and over-budget rejection; mapped stamps never self-promote | `docs/TIME_QUALITY.md` |
| Wrist depth audit and tray-plane fix | `tests/test_servo_observation.py`; three-pose camera-only re-capture | L1 + L5 (camera only) | **negative** — the depth path engages (sigma 0.0022, z 12.2 mm at pose C) but the wrist-to-top distance is 59-69 mm (vs 52.6 mm fallback) and the residual follows the pose; the P3 15 mm bound is still unmet | `docs/WRIST_DEPTH_AUDIT.md`; `evidence/wrist_capture_20261203/`; `evidence/two_view_20261203/` |
| j4-band kinematic package | 16 fixed-board poses, second board placement mapped by `board_alignment.json` | L5 (commanded motion, camera only) | **partial** — board spread 4.31 mm (0.62 deg), leave-one-out max 4.82 mm (0.92 deg); j4 55-56 deg still extrapolated; P3 two-view re-test not passed | `config/wrist_kinematics_piper_x.yaml`; `evidence/kinematic_20261203/` |
| Operator camera preview retirement | producer-only camera ownership; `--preview-jpeg` tap; MJPG -> RGB -> YUYV | L1 | pass, offline — the independent preview service and its tests are removed; other tools read the tap copies | `CHANGELOG.md`; `tests/test_servo_observation.py`; producer tests |
| JCR-MMR-002 bottle-brand detector profile | docs/config only | L0 | documented, **not a runtime gate** — YOLO-World (AGPL-3.0) + DINOv2/HSV profile, no weights or reference images, internal-only dataset, ADR 0005 licence boundary | `docs/JCR-MMR-002_BOTTLE_BRAND.md`; `docs/adr/0005-promptable-detector-licence-boundary.md`; `config/jcr-mmr-002_bottle_brand.yaml`; `LICENSE-REVIEW.md` |
| Midline-anchored slot fit | `scripts/slot_target.py` on the seated-tray capture | L1 + L5 (single seated image) | **partial** — long sides anchored on the tray silhouette centre; target `(0.19905, 0.00248)` m, yaw `0.973°`; free fit still 10.8 mm narrow, so a bias correction, not accuracy | `docs/SLOT_TARGET.md`; `evidence/slot_target_20261201/`; `tests/test_slot_target.py` |
| Wrist tray/slot corners and edge fit | synthetic refine at 0/15/-25/40 deg, perturbed seed; known rectangle + blank frame | L1 | pass, offline — seeded four-line fit returns the seed when implausible; <4 px on the synthetic cases; pixels only, no metric claim | `scripts/refine_corners.py`; `scripts/wrist_tray_corners.py`; `scripts/detect_corners.py`; `tests/test_refine_corners.py`; `tests/test_wrist_tray_corners.py` |
| labelme tray-pose dataset and target | `labelme_to_yolo_pose.py`, `labelme_to_target.py`, `pose_to_target.py` | L1 (offline; dataset external) | pass, offline — 39 frames val pose mAP50 0.995, centre 1.8 px median, grasp 6.5 px, yaw 6.9 deg; **same-session split only**, not cross-session accuracy; drafts are 5-18 px from human labels | `docs/LABELME_TRAY_POSE.md`; `tests/test_labelme_tray_pose.py` |
| Five-point align, placement gate, side seating | `tests/test_alignment_tools.py`; four real side-camera frames | L1 + L5 (camera only) | pass, offline/tool — hand-seated frame 0.9 mm / 1.9 mm; gate in/out; contour drop 68 px seated / 44 and 24 on rim / 0 empty; moved-camera refusal | `scripts/five_point_align.py`; `scripts/slot_zone.py`; `scripts/side_slot_check.py`; `tests/test_alignment_tools.py` |
| Pre-insert measure/correct loop | `scripts/insert_servo.py` | L1 (code only) | **not hardware-validated** — the loop exists at the pre-insert height; 1 mm clearance needs contact/self-centring and the place stage has no spiral/bias | `scripts/insert_servo.py` |
| Offline simulation | `python3 scripts/simulate_pipeline.py` | L3 | pass | `docs/EVIDENCE.md` |
| ROS build (host Jazzy) | `colcon build --packages-select ...` | L0 | pass (5 packages); Jazzy host default added 2026-11-28 | CI `ros-build-jazzy` |
| ROS build (Pi edge Humble) | `colcon build` on Pi 5 | L0 | historical pass (4 packages, 27.1 s); the Humble CI job was retired 2026-12-02 and the Pi edge is frozen | `docs/HARDWARE_BRINGUP.md` |
| Synthetic end-to-end | `ros2 launch ... synthetic_demo.launch.py` | L3 | pass | 10 Hz, match 99%+ |
| Pi 5 ARM64 build | `colcon build` on Pi 5 | L0 | pass (4 packages, 27.1 s) | `docs/HARDWARE_BRINGUP.md` |
| Pi 5 synthetic end-to-end | `ros2 launch ... synthetic_demo.launch.py` | L3 | pass (6.2/6.3 Hz, 99.4%, 48 ms) | `docs/HARDWARE_BRINGUP.md` |
| Wrist real data path | Aurora driver + mock detector | L5 (data path only) | pass | `docs/HARDWARE_BRINGUP.md` |
| Wrist bus TF | `wrist_tf` at 10 Hz | L5 (TF only) | pass (1000+ reads, 0 failures) | `docs/HARDWARE_BRINGUP.md` |
| Table-plane check | static pose fit | L5 (single pose) | pass (1.1 mm, 1.21°, RMS 0.61 mm) | `docs/HARDWARE_BRINGUP.md` |
| Cross-machine YOLO | Pi 5 edge → laptop RTX 3060 | L5 (detection only) | pass (16 detections, stamp preserved) | `docs/EVIDENCE.md` |
| External aligned depth (ADR 0004) | single RealSense owner, aligned depth | L5 (topology) | pass — colour ~6.5 Hz / aligned depth ~3.9 Hz on the rebuilt image | `evidence/hardware_20261124_adr0004/`; `jcheng-system` deploy acceptance |
| Split edge | per-camera ingress + fusion, static run 4 | L5 (single static run) | pass — cross-view 1.55 mm; fusion max/p95/final 2.14 / 1.64 / 1.96 mm | `evidence/hardware_20261124_split_edge/` |
| Dual-view tag run 9 | two-view tag run, 60 s | L5 (single run) | pass — cross-view 3.37 mm; p95 3.78 mm; final 1.19 mm | `evidence/hardware_20261124_dualview/` |
| Dual-view repeatability run 10 | repeat 60 s dual-view | L5 | inconclusive — wrist depth reader wedged at 7.5 s | `CHANGELOG.md` |
| Systemd split stack | five units active, stop propagation, restart budget/alert | L5 (single install) | pass — installed on the robot 2026-11-25; 22 static tests | `deploy/systemd/README.md`; `tests/test_systemd_deploy.py` |
| Advisor client (offline) | `pytest tests/test_detectors.py` with a fake transport | L1 | pass — JUDGE/SKIP/NO_MASK/error semantics | `docs/ADVISOR.md` |
| Advisor client (live HTTP smoke) | two frames, laptop → Orin | L3 (smoke) | pass — 0.961 / 0.973 score; 3.39 / 2.24 s; **not deployed** | `docs/ADVISOR.md` |
| D435i depth recovery | restart `armpi-rs-depth`, reset-failed ingress | L5 (recovery) | pass — documented recovery | `docs/FAILURE_MODES.md` §4.1 |
| Ore scene S1 (offline) | `scripts/ore_scene.py` synthetic and public Mendeley baselines | L1–L3 | pass — synthetic/public baselines; real-ore accuracy Unverified | `evidence/ore_scene_s1_20261126/`; `docs/ORE_SCENE_S1.md` |
| Multi-pose / motion accuracy | — | L5 | not run | — |

## 2. Verified claims

| Claim | Level | Evidence |
|---|---|---|
| The edge preserves the capture timestamp and the GPU returns it unchanged | L1–L3 | `test_*`; synthetic demo |
| Timestamp matching succeeds at ≥99% in synthetic runs | L3 | 10 Hz synthetic; Pi 5 99.4% |
| One two-view fused track is produced in synthetic runs | L3 | `docs/EVIDENCE.md` |
| The Pi 5 ARM64 build and synthetic run work | L5 (build/synthetic) | 27.1 s, 6.2/6.3 Hz, 48 ms |
| The wrist Aurora RGB/depth stream is available | L5 (data path) | 6.7–6.8 Hz RGB, 3.1–6.4 Hz depth |
| The wrist frame comes from bus-measured joints, not the command cache | L5 | `wrist_tf` 10 Hz, 0 failures |
| The wrist camera table-plane geometry is consistent at one static pose | L5 (single pose) | z difference 1.1 mm, tilt 1.21°, RMS 0.61 mm |
| Real YOLO detections cross machines with the original stamp | L5 (detection) | 2.06 fps, 55 ms, 16 detections |
| The external camera now publishes colour plus aligned depth under one RealSense owner | L5 (topology) | ADR 0004; `docs/DEPLOYMENT.md`; deploy acceptance |
| The split-edge pipeline isolates per-camera DDS participants and survives an ingress restart | L5 (static run) | run 4; `evidence/hardware_20261124_split_edge/` |
| A single 60 s dual-view tag run produces metric observations from both views | L5 (single run) | run 9; `evidence/hardware_20261124_dualview/` |
| A missing D435i depth stream is recoverable without moving the arm | L5 (recovery) | `docs/FAILURE_MODES.md` §4.1 |
| The systemd split stack maps one process per unit, restarts always, budgets restarts and alerts on failure | L0 + L5 (single install) | `tests/test_systemd_deploy.py`; `deploy/systemd/README.md` |
| The uplink relay copies compressed frames from domain 0 to domain 42 with the capture stamp unchanged | L1 (local Jazzy, domain 91 -> 42) | `docs/RELAY.md`; `ros2_ws/src/jcheng_perception_relay/test/test_relay_node.py` |
| The cell registry validates measured edges, composes `cell -> base_link -> top_optical/tcp_left`, and refuses an unmeasured template | L1 | `tests/test_cell_frame.py`; `config/cell_piper_x.yaml` |
| The cell frame, TCP, top-camera extrinsic/intrinsics and wrist intrinsics/hand-eye are recorded from the 2026-11-30 session | L5 (single session, partially verified) | `evidence/calibration_20261130_cell_frame/`; `config/cell_piper_x.yaml` |
| The top-camera planar solver reports the board centre in the cell frame within 1.5 mm of an independent measurement after a 76.5 mm move | L5 (single board, static) | `evidence/cell_target_20261130/results.json` |
| The top Gemini 335L depth target reproduces a board and a box at the recorded scale | L5 (single static pose each) | `evidence/depth_board_check_20261201/`; `evidence/depth_target_20261201/` |
| The side-wall yaw refinement reduces the box yaw spread | L5 (10 frames) | `evidence/depth_topface_20261201/` |
| A seedless whole-table search recovers the tray pose | L5 (recorded + live frames) | `evidence/box_detector_20261201_live/` |
| The depth node publishes a cell target on domain 42 at 2 Hz | L5 (live) | `evidence/depth_target_node_20261201/` |
| The seated-tray place slot is measured from the top camera without the TCP | L5 (single seated image) | `evidence/slot_target_20261201/`; `docs/SLOT_TARGET.md` |
| The advisor client turns only a `JUDGE` reply into a box and treats `SKIP`/`NO_MASK` as empty | L1 + L3 (smoke) | `tests/test_detectors.py`; `docs/ADVISOR.md` |
| No detector runs on the Pi 5 and no motion command is published | L0 | static tests; `docs/FAILURE_MODES.md` |
| The offline seat-witness builder classifies synthetic fixtures into the five declared verdicts and returns `unknown` for missing side view, conflicts or unfrozen tolerances | L1 (synthetic fixtures only) | `tests/test_seat_witness.py`; `tests/fixtures/seat_witness/`; `docs/SEAT_WITNESS.md` |

## 3. Not verified

| Item | Reason | Risk |
|---|---|---|
| Dual-view repeatability | Run 10 wrist depth reader wedged at 7.5 s | Full dual-view window is not repeatable |
| Multi-pose accuracy | Only one static arm pose was measured | Poses may not generalise; not cleared for motion |
| Real-ore accuracy / depth / multi-view / grasp | Offline ore-scene S1 uses synthetic and public baselines only | No real-ore product claim |
| Fixed-target and moving-target error | Not measured | No accuracy claim |
| 1 s occlusion recovery time | Not measured on hardware | Tracking recovery is unknown |
| GPU loss → COASTING → LOST timing | Not measured on hardware | Degradation timing is unknown |
| 30-minute stability, CPU/temperature/memory | Not run | Long-run stability is unknown |
| Domain isolation and telemetry mirroring | Not integrated with `jcheng-system` | Perception must not join the control domain |
| Fixed-cell absolute accuracy | The cell frame misses the proposed 5 mm hold-out gate (8.83 mm); the wrist hand-eye absolute translation is not cross-validated and the board moved between sessions | The cell/wrist poses are not a metrology claim |
| TCP / gripper geometry | The physical gripper is not the URDF `piper_x_with_gripper`; the 150 mm offset is measured but `Unverified` | Grasp planning cannot rely on the URDF TCP |
| Relay deployment | Local Jazzy two-context tests only; real Pi/laptop topology, CycloneDDS discovery and a systemd unit are not deployed | Domain-42 consumers are not yet fed by the real cell |
| Depth absolute accuracy | The depth/colour rectangles differ 23 mm in y on the lidded box and the 0.8446 scale root cause is unknown | No absolute-accuracy claim; the MVE still needs a sanity gate |
| Translucent reagent-tray depth | The transparent top returns the internal compartment grid; the MVE size gate rejects the payload | The tray uses the colour path; depth cannot localise it |
| Fused top+wrist servo on hardware | Only top-only camera shadow runs exist; the wrist view was rejected with the arm parked at zero, and the wrist raw depth scale is Unverified | The dual-view accuracy and the wrist metric scale are unproven |
| Wrist two-view metric after the 2026-12-03 re-capture | The depth path is active but measures 59-69 mm across poses (worse than the 52.6 mm fallback) and the residual follows the pose | The P3 15 mm bound is unmet; the wrist stays advisory (top-primary) |
| j4 58-74 deg kinematic model | The 16-pose package improves the board fit (4.31 mm spread) but the P3 two-view re-test has not passed; j4 55-56 deg is extrapolated | The wrist FK in the servo band is not validated |
| JCR-MMR-002 bottle-brand detector accuracy/licence | Documentation/config only; no weights, no reference images, no runtime import, internal-only dataset | Detection quality is unmeasured and AGPL/commercial licensing is unresolved |
| Servo tracker in a closed loop | The tracker is offline/shadows only; prediction wins only on a constant-velocity simulation and holds beat extrapolation on a start-stop sweep | Control must gate on `source_age_s <= 0.25`; no closed-loop claim |
| Keypoint tray pose | The YOLO11n-pose models are 4.6-5.0 px median, above the 1 px P1 criterion, with 68 training frames and a low-contrast rim | Keypoints stay a coarse seed/tracker, not a pose source |
| Moving-target object identity | The 10 Hz shadow run saved no in-motion frame; identity is inferred from trajectory smoothness | The moving-target result is a consistency check, not a tracked-identity claim |
| Depth target node contract | The `CellTarget` JSON is a temporary `std_msgs/String` transport; no contracted message exists | A consumer may break when the message is contracted |
| Motion integration | Not started | Poses are advisory only |
| Interface contract adoption | No runtime imports of `jcheng_interfaces`; the message package is provisional | Explicit v0.2.0 waiver (2026-11-27); the pin is added at promotion |
| Advisor client deployment | Only offline tests and a two-frame HTTP smoke; the capacity run processed 36/120 (30%) at 1 Hz | Not usable as a production detector at the tested rate |
| Jazzy GPU image | `deploy/Dockerfile.gpu` moved to the Jazzy base (2026-11-28); not rebuilt or GPU-verified | GPU runtime on the Jazzy image is unverified |
| Systemd-stack long-run stability | Installed and observed; the longest idle window recorded is ~4.5 min | Longer stability is unknown |
| Physical seat-witness verdicts | Only synthetic fixtures exist; tolerances, measurement positions and the calibration hash are not site/QA-confirmed (E09) | No physical seating accuracy, edge-only or slip claim |

## 4. Limitations

- The synthetic and single-pose results are not a general accuracy claim.
- The external camera uses aligned depth (ADR 0004), but multi-pose metric
  accuracy has not been measured.
- The 2026-11-25 dual-view result is a single 60 s run; the wrist depth DDS
  reader can still wedge, so a repeatable full window is not established.
- The current poses must not be used for motion; integration must pass
  `jcheng_safety` and `jcheng_motion`.
- The 2026-12-01 depth target is a static-scene result: the box and board
  repeatability numbers do not establish absolute accuracy, and the depth/colour
  y offset (23 mm) and the 0.8446 scale root cause remain unresolved.
- The translucent reagent tray cannot be localised from the depth stream; the
  colour known-rectangle path is the only supported route for that object.
- The depth node publishes a temporary JSON `std_msgs/String`, not a contracted
  `CellTarget` message.
- The place-slot measurement is one seated image on one fixture; the empty-frame
  recheck shows the fixture did not move, but it is not a repeatability or
  accuracy series.
- The repository does not consume the interface contract at runtime (current
  `jcheng-interfaces` v0.6.0); this is an explicit waiver recorded in the
  ecosystem acceptance, not an adoption.
- The 2026-12-03 wrist re-capture is a negative metric result: the depth path
  engages but the two-view residual is 59-69 mm and pose-dependent. It does not
  establish the wrist as a metric view.
- The JCR-MMR-002 detector profile adds no runtime path, weights or reference images.
  Ultralytics YOLO-World is AGPL-3.0 and needs legal sign-off or a commercial
  licence before any runtime/service use; the `1015` dataset is internal-only.
- The systemd split stack was installed and observed on the robot on
  2026-11-25; the 22 deploy tests are static checks, not a runtime gate.
- The advisor client is not part of the running pipeline; its two-frame HTTP
  smoke validates the client/service handshake only, not detection quality or
  sustained throughput.
- A container restart can leave the D435i depth unit closed; the recovered
  procedure restarts `armpi-rs-depth` and the ingress.
- Model weights and third-party runtimes carry their own licenses.
- The seat-witness report builder is a draft offline schema/verdict tool. It is
  not evaluated on camera or robot data, and its verdicts carry no hardware
  claim until site/QA freeze the tolerances and a labelled physical sequence
  exists.

## 5. Sign-off

| Role | Name | Date |
|---|---|---|
| Operator | JerichoCheng | 2026-12-01 |
| Reviewer | pending | — |

## 6. Machine-readable report

None. Per-run reports, when produced, must validate against
`jcheng-interfaces/schemas/acceptance-report.v1.schema.json`.
