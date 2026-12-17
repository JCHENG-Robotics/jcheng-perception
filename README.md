# JCHENG Perception

**English** | [简体中文](README.zh-CN.md)

**Distributed robot perception (design D).** The Raspberry Pi 5 acquires images,
decodes depth, maintains TF, keeps timestamp-indexed rings, back-projects 3D
points, associates targets and runs the Kalman fusion; the laptop GPU runs two
asynchronous YOLO detectors. Images cross ROS 2 compressed, detections return
with the **capture timestamp**, the Pi 5 matches depth and TF by that timestamp,
weights the two views by distance-dependent variance, and publishes one fused
target pose for the arm planner.

> Status: **Experimental** — v0.2.0 release candidate as of 2026-12-06: code,
> offline simulation,
> single-host synthetic, Pi 5 ARM64 synthetic, the wrist real-camera data path,
> bus-measured wrist TF, the single static-pose table-plane check, the
> cross-machine YOLO detection path, the ADR 0004 aligned external camera, the
> split-edge ingress/fusion pipeline, the systemd-managed split stack, a single
> 60 s dual-view tag run and the offline ore-scene S1 pipeline are verified.
> Multi-pose accuracy, a repeatable full dual-view window, real-ore accuracy and
> motion integration are not. The supported build path is Jazzy (2026-12-02);
> the legacy Pi 5 edge is frozen on its Humble vendor container and is no
> longer CI-gated. The SAM3 + Qwen advisor client is offline-tested
> and live-smoke-tested but **not deployed** in the pipeline.
> **Fixed cell (2026-11-30):** the PiPER X cell-frame registry records a
> measured cell datum, TCP, top-camera extrinsic and wrist intrinsics and a
> measured wrist hand-eye; the cell frame misses its proposed 5 mm hold-out
> gate (8.83 mm leave-one-out max) and stays **Partially verified**. The
> top-camera planar cell-target solver agrees to 1.5 mm with an independent
> top-camera measurement. The domain-42 uplink relay passes local two-context
> tests; the real Pi/laptop topology and a systemd unit are **not deployed**.
> None of these adds a motion command.
> **Fixed-cell depth (2026-12-01):** the top Gemini 335L depth stream now feeds
> a ROS-free `depth_target` core and a 2 Hz `/perception/cell_target` ROS node on
> domain 42. The SDK depth unit is scaled by the cell-consistent 0.8446
> multiplier; a 17 mm board check lands within 0.3 mm / 0.5 deg / 1.1 mm of the
> chessboard PnP, and a translucent lidded box has 2.3 mm p95 x/y, 0.4 mm
> height and 2 deg yaw repeatability over 10 frames. Side-wall RANSAC reduces
> the box yaw std to 0.24 deg. The whole-table tray search runs without an
> operator seed (worst edge RMS 0.74 mm) and the live node ran 20 frames at
> 2.0 Hz with 0.40 deg yaw std. The translucent reagent-tray top is not
> measurable in the depth band (the SDK returns the internal compartment grid);
> the colour known-rectangle path is used for that tray, and the depth payload
> is rejected by the MVE size gate. A seated-tray place-slot measurement
> (`slot_target.py`, `slot_measurement.v1`) records the pocket at
> `(0.19905, 0.00248)` m, yaw `0.973°`, rim 4.8 mm; the fixture was re-checked
> empty ~45 min later and had not moved at the pixel level. This is one seated
> image, partially verified. No arm motion is added.
> **Dual-camera servo (2026-12-02):** a top Gemini 335L + wrist Gemini 305
> producer (`config/servo_fusion.yaml`, `servo_observation`,
> `scripts/live_fused_target.py`) fuses colour-top and colour+depth-wrist
> observations into a `servo_target.v1` payload for the system SERVO path.
> The mask/ROI, contour-selection, wrist depth-scale, corner-plane and yaw
> (modulo pi, cell-plane fit) defects found during bring-up are fixed, and the
> cross-view gate rejects views that disagree by more than 30 mm / 15 deg. A
> constant-velocity pose tracker and a `--tracker shadow` sidecar were added;
> the tracker raises valid targets from 61/81 to 75/81 and a control target
> must gate on `source_age_s <= 0.25`. The live producer is **camera-only**:
> one static top-view shadow run (25 targets, 5 Hz) and one 30 s 10 Hz
> moving-target shadow run (290/294 measured, 0.015 mm median 100 ms
> prediction error) are recorded, but the fused top+wrist path has not run on
> hardware, the wrist view was rejected with the arm parked at zero, and no
> motion command is published. **Offline evaluation (2026-12-02):** a
> YOLO11n-pose tray-corner benchmark (full-frame and ROI-crop) does not meet
> the P1 exit criterion (4.6-5.0 px median), so sub-pixel pose stays with the
> known-rectangle edge fit. The D18 hand-eye qualification gate and the R5
> clock-domain/quality registry are offline additions; the cell hand-eye
> record remains **Partially verified** and the wrist raw depth scale stays
> Unverified.
> **Fixed-cell wrist and JCR-MMR-002 (2026-12-03):** the wrist depth path was audited
> and two defects fixed (an out-of-frame corner is now NaN instead of a wrapped
> slice, and the fallback deprojects undistorted corners). The tray depth path
> now fits a 7x7 inset top plane instead of gating on corner heights, and a view
> without a usable depth plane is rejected instead of falling back to a biased
> monocular rectangle. A three-pose re-capture with the depth path active still
> measured 59-69 mm wrist-to-top distance (larger than the 52.6 mm fallback) and
> the residual changes with the pose, which points at a kinematic gap in the j4
> 58-74 deg band rather than the plane fit. The kinematic package was extended
> to 16 board poses (board spread 4.31 mm, leave-one-out 4.82 mm) but the P3
> two-view 15 mm bound is still unmet, so the wrist metric stays **Unverified**
> and top-primary stands. The independent operator camera-preview service was
> retired: the producer is now the only camera owner and the colour profile
> falls back MJPG -> RGB -> YUYV. The JCR-MMR-002 bottle-brand detector (two-stage
> YOLO-World + DINOv2/HSV) is documented as a **config/reference profile only**
> under ADR 0005: Ultralytics YOLO-World is **AGPL-3.0**, the detector stays
> optional and non-default, no weights or brand reference images are in git, and
> the internal-only `1015` dataset may not be redistributed; legal sign-off is
> required before any runtime use. No motion command is published.
> **Tray-pose labels and placement tools (2026-12-04/05):** operator-clicked
> top-face labels (`tray` polygon, `tray_center`, two outer `grasp` midpoints)
> become a YOLO11-pose dataset (`labelme_to_yolo_pose.py`), a detector-drafted
> review pass and a pick target from the labels or a pose model
> (`labelme_to_target.py`, `pose_to_target.py --dense`). 39 frames reach val pose
> mAP50 0.995 with 1.8 px median centre, 6.5 px grasp and 6.9 deg yaw, but the
> val split is one session, so it is same-session generalisation only, not
> cross-session accuracy. The two measured rules are: project every shape at its
> own height (one plane fabricates 33 mm) and never compare a pixel-measured
> polygon with a nominal-size rectangle. Classical wrist tray/slot corner
> detection plus edge-fit refinement (`wrist_tray_corners.py`,
> `refine_corners.py`, `detect_corners.py`) stays pixel-only and falls back to
> the seed when the fit is not plausible. The slot fit now anchors the long sides
> on the seated tray's silhouette centre, moving the recorded target from
> `(0.19908, 0.00044)` to `(0.19905, 0.00248)` m (yaw `0.973°`); the free fit is
> still 10.8 mm narrow, so this corrects a known bias, not accuracy. Five-point
> tray/slot alignment, the 100 mm placement gate (`slot_zone.py`) and the
> side-camera seating check (68 px seated / 44 and 24 on the rim / 0 empty) are
> verified offline; `insert_servo.py` has not run on hardware and a 1 mm pocket
> still needs contact/self-centring. The Humble Pi edge CI job is retired; Jazzy
> is the supported build path.
> This repository contains no model weights, no vendor code and publishes no
> motion command.
> **Ore scene understanding (offline S1, 2026-11-26):** a ROS-free
> `jcheng_perception_scene` submodule adds instance masks, a versioned scene
> state, a reproducible CLI and mask-AP evaluation. Synthetic pipeline metrics
> are verified; real-ore accuracy is **Unverified**. No DDS, device, depth or
> motion path is added. See [docs/ORE_SCENE_S1.md](docs/ORE_SCENE_S1.md).
> English canonical; the Chinese README is a translation.

---

## Offline retention observer (2026-12-07)

An [offline retention observer](evidence/20261206_retention_observer/README.md) classifies synthetic feature windows and generated ArUco images.

## Progress through 2026-12-17

The offline seat-witness report builder ([#92](https://github.com/JCHENG-Robotics/jcheng-perception/pull/92),
2026-12-17) adds `scripts/seat_witness.py` and `docs/SEAT_WITNESS.md`. It builds
a `jcheng.perception.seat_witness.v1` record from an observation JSON and
site/QA-frozen tolerances and returns `seated`, `edge_only`,
`lateral_aligned_not_vertical`, `slipped_after_release` or `unknown`;
`unknown` is never counted as success. Synthetic positive, negative and unknown
fixtures plus tests are included. This is a draft, offline-only builder: no
camera, robot or DDS access and no result claim. Tolerances, measurement
positions and the calibration hash remain unfrozen until site/QA sign-off (E09).
The ROS-free suite is **420 passed, 2 skipped** (local run 2026-12-17; the two
skips need `rclpy`).

## Progress through 2026-12-10

No runtime or evidence landed after the 2026-12-07 sync except documentation:
the `JCR-MMR-002` identity rename ([#89](https://github.com/JCHENG-Robotics/jcheng-perception/pull/89),
2026-12-07) re-applied the config and docs identity with no detector or runtime
change. The ROS-free suite is **412 passed, 2 skipped** (local run 2026-12-10;
the two skips need `rclpy`). The ArUco retention tests conditionally skip when
the OpenCV build exposes `cv2.aruco` but not `detectMarkers`. Retention and slip
accuracy, wrist raw depth scale, repeatable dual-view, multi-pose accuracy and
motion integration remain **Unverified**; the retention observer is still
synthetic-only with no labelled physical in-hand sequence.

## 1. Why this split

| Constraint | Design response |
|---|---|
| Pi 5 compute is limited; YOLO would block acquisition/control | All YOLO runs on the laptop GPU; the Pi 5 does millisecond-scale geometry and filtering |
| The two cameras run at different rates (Aurora 12 Hz RGB / 8 Hz depth) | Every message keeps its capture timestamp; the Pi 5 looks up the depth and TF rings by timestamp |
| Wrist-camera TF and image must align while moving | Depth frames use the TF at their own timestamp; the ring interpolates linearly + slerp |
| External and wrist cameras have complementary accuracy | Information weighting by covariance, range, confidence and occlusion |
| Occlusion tolerance | The other view keeps tracking when one fails; the track coasts briefly and is then lost |
| Model iteration must not disturb control | GPU hot reload, one model per camera, bounded async queues, best-effort status streams |
| Startup transients produce duplicate tracks | Cross-camera duplicate merge (same label, distance gate, strict same-camera gate) |

## 2. Data flow

```text
        D435i (USB3, external)               Aurora 930 (wrist, USB2)
               │                                      │
               └──────────────┬───────────────────────┘
                              ▼
                 ┌──────────────────────────────┐
                 │  Pi 5 · jcheng_perception_edge│
                 │  · RGB acquisition / JPEG     │
                 │  · depth ring + TF ring       │
                 │  · 3D back-projection / association / weighted fusion │
                 │  · Kalman prediction / 30 Hz output │
                 └───────┬───────────────▲───────┘
       CompressedImage   │               │  Detection2DArray
       + capture stamp   ▼               │  + original capture stamp
                 ┌──────────────────────────────┐
                 │ Laptop GPU · jcheng_perception_gpu │
                 │  · per-camera async queue/thread │
                 │  · YOLO (Ultralytics/OpenVINO) │
                 │  · keypoints / hot reload / latency stats │
                 └──────────────────────────────┘
                              │
                              ▼
                 /perception/targets  FusedTargetArray
                 → grasp planning / drop recheck
```

**Key contract: the GPU node never rewrites `header.stamp`.** It returns the
Pi 5 capture time unchanged. When timestamp matching fails the observation is
dropped; a "latest frame" is never substituted.

## 3. Camera roles

| Camera | Role | Main duty | Typical range |
|---|---|---|---|
| Chassis-front RealSense D435i | `external` | coarse localisation, target search, drop recheck | 0.15–2.0 m |
| Wrist Aurora 930 | `wrist` | fine grasp keypoints, close-range pose | 0.10–0.90 m |

Task phases: `SEARCH → COARSE → ACQUIRE → FINE → DROP_RECHECK`. The external
camera dominates in `COARSE`/`DROP_RECHECK`, the wrist camera in `FINE`; the
phase prior only shifts relative information weight — absolute accuracy is
still set by the range-dependent depth variance.

## 4. Repository layout

```text
jcheng-perception/
├── config/
│   ├── cameras.yaml              # real cameras/topics/noise/range
│   ├── cameras_synthetic.yaml    # synthetic demo
│   ├── wrist_tf.yaml             # bus-measured wrist TF / hand-eye / servo mapping
│   ├── fusion.yaml               # association / filtering / phase priors
│   ├── fusion_demo.yaml
│   ├── frames.yaml               # external static extrinsic fallback
│   ├── cell_piper_x.example.yaml # cell/world frame registry (template)
│   ├── cell_piper_x.yaml         # measured cell registry (2026-11-30)
│   ├── gpu.yaml                  # real GPU model path (Ultralytics)
│   ├── gpu_mock.yaml             # model-free demo
│   ├── gpu_onnx.example.yaml     # ONNX Runtime CPU
│   ├── gpu_openvino.example.yaml # OpenVINO IR CPU
│   ├── gpu_tag.yaml              # AprilTag reference-point mode
│   ├── gpu_shadow.example.yaml   # shadow-model template
│   ├── ore_scene.yaml            # offline ore S1 (synthetic defaults)
│   └── ore_scene_public_40_70mm.yaml  # offline ore S1 (public 5 MP profile)
├── docs/
│   ├── ARCHITECTURE.md           # node roles, processes/threads, data flow
│   ├── TOPICS.md                 # topics/QoS/field semantics
│   ├── TIMESTAMP_AND_TF.md       # timestamp and TF contract
│   ├── FUSION.md                 # weighting, phases, filtering
│   ├── DEPLOYMENT.md             # Pi 5 + laptop deployment
│   ├── MODEL_ITERATION.md        # model iteration / hot reload / debugging
│   ├── CALIBRATION.md            # reuse / update calibration
│   ├── CELL_FRAME.md             # cell/world frame registry and SOP (Chinese)
│   ├── RELAY.md                  # domain-42 uplink relay boundary and tests (Chinese)
│   ├── templates/                 # evidence bundle templates
│   ├── FAILURE_MODES.md          # faults and degradation
│   ├── EVIDENCE.md               # verification record for this version
│   ├── ORE_SCENE_RESEARCH.md     # ore scene research (Chinese)
│   ├── ORE_SCENE_UNDERSTANDING.md# architecture/module boundaries (Chinese)
│   ├── ORE_SCENE_ROADMAP.md      # S0-S8 roadmap (Chinese)
│   ├── SCENE_REPRESENTATION.md   # scene state v1 design (Chinese)
│   ├── ORE_SCENE_EVALUATION.md   # evaluation protocol (Chinese)
│   ├── ORE_SCENE_S1.md           # S1 validation report (Chinese)
│   └── adr/
├── deploy/systemd/               # split-stack systemd units for the Pi host
├── ros2_ws/src/
│   ├── jcheng_perception_msgs/   # provisional IDL (M2 promotes to jcheng-interfaces)
│   ├── jcheng_perception_core/   # pure Python, no ROS dependency
│   ├── jcheng_perception_edge/   # Pi 5 node + synthetic scene + wrist_tf
│   ├── jcheng_perception_gpu/    # laptop GPU detector node (YOLO + sam3_advisor)
│   ├── jcheng_perception_relay/  # domain-0 uplink copy to capability domain 42
│   └── jcheng_perception_scene/  # offline ore S1 (ROS-free, no weights)
├── scripts/
│   ├── simulate_pipeline.py      # offline full-pipeline simulation
│   ├── ore_scene.py              # offline ore S1 CLI
│   ├── cell_frame.py             # cell frame validator/composer/fit-touch
│   ├── cell_target.py            # planar target in the cell frame (top camera)
│   ├── slot_target.py            # place slot from a seated tray
│   ├── run_core_tests.sh
│   └── check_repo.sh
├── tests/                        # 414 ROS-free tests
└── capability.yaml
```

## 5. Quick start

### 5.1 Core only (no ROS, no hardware)

```bash
python3 -m pytest tests -q
python3 scripts/simulate_pipeline.py
```

The simulation covers a moving target, an external occlusion window, GPU
latency, TF interpolation, two-view fusion and `DROP_RECHECK`.

### 5.2 Build the ROS 2 packages

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash     # supported build path since 2026-12-02
colcon build --packages-select \
  jcheng_perception_msgs jcheng_perception_core \
  jcheng_perception_edge jcheng_perception_gpu \
  jcheng_perception_relay \
  jcheng_perception_scene          # offline ore S1 only; omit for runtime-only builds
source install/setup.bash
```

The legacy Pi edge (frozen vendor Humble container) is unsupported: it is not
CI-gated and must not be treated as a deployment target. Rebuild the edge
container on Jazzy before any new edge deployment.

### 5.3 Single-host synthetic demo (no model, no GPU)

```bash
export ROS_DOMAIN_ID=77                # isolate from stale DDS participants
ros2 launch jcheng_perception_gpu synthetic_demo.launch.py
```

Expected: **one** two-view track on `/perception/targets`, `phase=3` (FINE),
weights around `external 0.2 / wrist 0.8`, and `match_success_rate≈1.0` on
`/perception/status`.

### 5.4 Real deployment

```bash
# Pi 5 (robot container/host; source the vendor workspace first for
# ros_robot_controller_msgs and the bus service)
ros2 launch jcheng_perception_edge pi5_edge.launch.py
# this launch also starts wrist_tf by default; it can run alone:
# ros2 launch jcheng_perception_edge wrist_tf.launch.py

# Laptop GPU
ros2 launch jcheng_perception_gpu laptop_gpu.launch.py

# Optional: copy the uplink frames from domain 0 to the capability domain 42
# for the M3 skill-intent consumer (same JPEG bytes and capture stamp)
ros2 run jcheng_perception_relay uplink_relay --config \
  "$(ros2 pkg prefix jcheng_perception_relay)/share/jcheng_perception_relay/config/relay.yaml"
```

The relay is a thin cross-domain copy; its boundary, configuration and
validation are in [RELAY.md](docs/RELAY.md). It has no systemd unit yet.

Production uses the systemd split stack (`deploy/systemd/`), one unit per
ingress/fusion/TF process with restart budgets and an `OnFailure` alert; see
[deploy/systemd/README.md](deploy/systemd/README.md). The units run
`docker exec` wrappers on the Pi host and add no device or motion access.

Deployment, DDS, camera drivers and single-device ownership conflicts are in
[DEPLOYMENT.md](docs/DEPLOYMENT.md). The real wrist TF must come from
`wrist_tf`'s bus-measured joints, not the vendor `/joint_states` command cache;
a wrist observation is dropped when `camera_optical_measured` is missing.

## 6. Output contract

| Topic | Type | QoS | Semantics |
|---|---|---|---|
| `/perception/uplink/<cam>/image_compressed` | `sensor_msgs/CompressedImage` | best effort, depth 1 | JPEG; `header.stamp` = capture time |
| same uplink topics on domain 42 | `sensor_msgs/CompressedImage` | best effort, depth 1 | `uplink_relay` copy from domain 0; bytes, format and stamp unchanged |
| `/perception/detections/<cam>` | `Detection2DArray` | best effort, depth 10 | image-frame boxes/keypoints; stamp returned unchanged |
| `/perception/observations/<cam>` | `TargetObservation` | best effort, depth 10 | single-camera 3D observation (debug/evidence) |
| `/perception/targets` | `FusedTargetArray` | best effort, depth 10 | fused target; 30 Hz predicted output |
| `/perception/status` | `PerceptionStatus` | best effort, depth 5 | match rate, latency, phase, track count |
| `/perception/gpu_status` | `GpuStatus` | best effort, depth 5 | GPU queue/inference/model version |
| `~/drop_recheck`, `~/reset` | `std_srvs/Trigger` | service | force drop recheck / clear tracks |

Full fields: [TOPICS.md](docs/TOPICS.md).

## 7. Measured behaviour (synthetic, 2026-11-23)

| Metric | Measured |
|---|---|
| Per-camera uplink/detection/observation | 10 Hz / 10 Hz / 10 Hz |
| Timestamp match rate | 99.0–100% |
| Detection capture → edge callback | 27–40 ms (same host, mock detector) |
| Edge callback cost | image 0.4 ms, depth 0.1 ms, detections 0.6 ms, publish 1.3 ms, tf 0.3 ms |
| Output track | 1 confirmed, two-view fused, weights 0.21 / 0.79, phase FINE |
| Real-model CPU smoke | ONNX 197.5 ms / OpenVINO 126.7 ms / Ultralytics 1.04 s (first frame), 4 boxes each |
| Real-model GPU smoke | RTX 3060: Ultralytics steady **9.0 ms (FP32) / 7.4 ms (FP16)** per image; ROS node 54.3 ms/frame average |
| Unit tests | 420 passed, 2 skipped (`main`, 2026-12-17) |
| colcon build | 5 packages (Jazzy host) |

> These synthetic numbers are not hardware accuracy or latency validation. The
> real-model smoke test is **single-image inference**, not Pi 5/camera/network
> end-to-end performance.

> An isolated venv has **ONNX Runtime 1.32.0**, **OpenVINO 2026.4.1**,
> **PyTorch 2.9.1+cu128 / 2.6.0+cpu, torchvision 0.24.1+cu128 / 0.21.0+cpu,
> Ultralytics 8.4.216**; the CUDA build uses the RTX 3060 and
> `torch.cuda.is_available()=True`. The ROS node verified ONNX Runtime,
> Ultralytics CPU and CUDA through the venv Python.

### 7.1 Pi 5 and real cameras (data path + TF + aligned depth + dual-view)

| Item | Result |
|---|---|
| Pi 5 ARM64 build | 4 packages, 27.1 s |
| Pi 5 synthetic end-to-end | 6.2/6.3 Hz, match 99.4%, 48 ms latency, one two-view track |
| Wrist Aurora | driver rebuilt from the local SDK; RGB 6.7–6.8 Hz, depth 3.1–6.4 Hz, 640×400 |
| Wrist real data path (mock blue detector) | GPU 4.9 Hz / 0 failures; edge emitted `blue_block-001`, FINE, wrist weight 1.0 |
| Wrist metric TF | `wrist_tf` bus-measured at 10 Hz, 1000+ reads / 0 failures; `camera_optical_measured` |
| Table-plane check | z=-0.0836 m (reference -0.0825 m, difference 1.1 mm), tilt 1.21°, RMS 0.61 mm; **single static pose** |
| Cross-machine real YOLO (external) | laptop RTX 3060 + CycloneDDS; GPU 2.06 fps / 55 ms, edge received 16 detections; capture stamp returned unchanged (run on the earlier split camera topology) |
| External camera (ADR 0004) | Executed 2026-11-24: `armpi-ext-cam.service` disabled; `armpi-rs-depth.service` owns the D435i and publishes colour + aligned depth; config uses `/camera/aligned_depth_to_color/image_raw` |
| Aligned-depth rate | Colour ~6.5 Hz / aligned depth ~3.9 Hz on the rebuilt 2026-11-25 image (`jcheng-system` deploy acceptance) |
| Split edge | Per-camera ingress + fusion with respawn; static run 4: 134 external + 226 wrist observations, cross-view 1.55 mm, fusion max/p95/final 2.14 / 1.64 / 1.96 mm; the external ingress watchdog restarted at 25 s and the fused track survived |
| Systemd split stack | One unit per process (2 ingress + fusion + wrist/ext TF) with `Restart=always`, a 10/300 s budget and an `OnFailure` alert; installed and observed on the robot 2026-11-25; 22 static deploy tests |
| Advisor client | `sam3_advisor` backend: `JUDGE` -> one `sam3:<prompt>` box, `SKIP`/`NO_MASK` -> empty, transport errors -> `DetectorError`; two-frame live HTTP smoke 0.961 / 0.973; **not deployed** in the pipeline, capacity ~0.52 req/s |
| Dual-view tag run 9 | 240 external + 195 wrist observations over 60 s; cross-view 3.37 mm; fused p95 3.78 mm, final 1.19 mm, max 10.03 mm (12.4 mm view-switch transient); no 67 mm reference step |
| Repeatability run 10 | External stream continuous for 60 s (267 observations); the wrist depth reader wedged at 7.5 s (26 observations); the full dual-view window is **not repeatable** |
| D435i depth recovery | If depth is missing (`uvcvideo -71`), restart `armpi-rs-depth`, then `reset-failed`/start the ingress; documented in [FAILURE_MODES.md](docs/FAILURE_MODES.md) |

> The dual-view result is a single 60 s run; run 10 shows the wrist depth DDS
> reader can still wedge, so the full dual-view window is not yet repeatable.
> The aligned-depth topology is deployed; multi-pose/fixed-target accuracy and
> TF lag during motion remain unverified. The current poses must not be used
> for motion. The test sent no motion command.

### 7.2 Fixed PiPER X cell (2026-11-30)

| Item | Result |
|---|---|
| Cell frame (`cell -> base_link`) | Four hand-guided touch points A/B/C/D; fit RMS 4.7 mm, in-sample max 6.19 mm, leave-one-out max 8.83 mm; **Partially verified** (the proposed 5 mm max is exceeded). Cell origin is the base front-edge centre (front edge to `base_link` 56 mm) |
| Top-camera extrinsic (`cell -> camera_color_optical_frame`) | One flat 11x8 / 17 mm chessboard pose; reprojection RMS 0.204 px, board-plane RMS 0.293 mm, 4-fold held-out max 0.577 mm; **Partially verified** |
| Top-camera intrinsics | Gemini 335L 640x480 MJPG; RMS 0.164 px |
| Wrist intrinsics | Gemini 305, 640x480 MJPG, 36 accepted views; `fx=369.732 / fy=369.880`, RMS 0.117 px; free and fixed-principal-point solves agree within 0.6% |
| Wrist hand-eye (`flange_link -> camera`) | TSAI over a 7-waypoint adapter trajectory; 225 board detections (0.09 px median); 3.12 mm max / 1.28 mm RMS translation spread, 0.54° rotation spread; TSAI/PARK/HORAUD/DANIILIDIS agree within 1 mm; measured optical axis **25.5°** from flange z, not the nominal 30°; **Partially verified** (absolute translation is not cross-validated) |
| TCP | Measured 150 mm full flange-to-fingertip offset; **Unverified** (the physical gripper is not the URDF `piper_x_with_gripper`) |
| Planar cell target (top camera) | Two recorded images 76.5 mm apart in x and a 10-frame live run; the moved board agrees with the independent top-camera PnP to **1.5 mm** (5 mm gate); live static spread p95 0.087 mm / max 0.114 mm (a repeatability floor, not independent samples) |
| Domain-42 uplink relay | Copies `CompressedImage` byte-for-byte with the capture stamp; 7 ROS-free config + 3 local Jazzy two-context tests (source domain 91 -> 42); sink must be 42; **not deployed** on the real Pi/laptop topology |

> No CAN frame was sent for the cell measurement, TCP or top-camera work; the
> follower was hand-guided in teach mode. The wrist hand-eye used a supervised
> adapter trajectory. These are static calibration records, not a runtime TF
> publisher, and the poses remain advisory.

### 7.3 Fixed-cell wrist follow-up and JCR-MMR-002 profile (2026-12-03)

| Item | Result |
|---|---|
| Wrist depth audit | All 143 wrist records across the P3 captures carry the fixed-height monocular fallback (z 0.017, sigma 0.006); the depth gate rejected the cropped oblique band. Two defects fixed: `_sample_corner_depth` (out-of-frame corner is NaN, 65535/zero sentinels dropped) and undistorted-corner deprojection in the fallback. **P3 bound still unmet; wrist Unverified** |
| Tray-top plane fit | A 7x7 inset grid within the rectangle, samples within 30 mm of the tray height, least-squares plane fit and ray projection; engages the depth path on the Orin (sigma 0.0024, z 0.0124 m). Not sufficient alone to meet the 15 mm two-view gate |
| Rejected wrist view | A view without a usable depth plane now raises `ServoObservationError` and is reported as "wrist view rejected" instead of blending a biased monocular rectangle; an accepted wrist observation scores 0.9 with zero occlusion |
| Wrist re-capture | Three commanded poses; poses B/C captured. The depth path is active at pose C (sigma 0.0022, z 12.2 mm) but the wrist-to-top distance is **59-69 mm** (vs 52.6 mm for the fallback) and the residual direction changes with the pose. **Negative result:** the depth plane fit is not the dominant residual; the j4 58-74 deg kinematic gap is the next lead. `evidence/wrist_capture_20261203/` |
| Kinematic package, j4 band | Six poses at j4 65-89 deg plus a second board placement at j4 57-62 deg, merged to 16 poses with a recorded board alignment; board spread 4.31 mm (0.62 deg), leave-one-out max 4.82 mm (0.92 deg); `--board-base` anchors the fit to 17 parameters. j4 55-56 deg is still extrapolation. `evidence/kinematic_20261203/` |
| Operator camera preview | Retired. The perception producer is the only process that opens the cameras; with `--preview-jpeg` it publishes `<top\|wrist>.jpg` copies and other tools read those copies. Colour profile falls back MJPG -> RGB -> YUYV. One producer per run; never share a USB hub with the CAN adapters |
| JCR-MMR-002 bottle-brand detector | **Documentation/config only, not a runtime default.** Two-stage YOLO-World (open-vocabulary) + DINOv2/HSV brand check, `imgsz=1280`, `conf/iou 0.2/0.5`; known weaknesses include 2 reference images per brand and an untested negative set. Ultralytics **AGPL-3.0**; no weights/reference images in git; `1015` dataset internal-only (`consent: not recorded`, `redistribution: none`); legal sign-off before any runtime use. `docs/JCR-MMR-002_BOTTLE_BRAND.md`, `docs/adr/0005-promptable-detector-licence-boundary.md`, `config/jcr-mmr-002_bottle_brand.yaml` |

> The 2026-12-03 wrist work is camera-only and adds no motion command. Top-primary
> (top weight 1.0 / wrist 0) remains the servo decision; the wrist metric stays
> **Unverified** until the P3 two-view <= 15 mm bound passes.

## 8. Design boundaries

- **No motion control**: publishes no `cmd_vel`, joint, gripper, serial or CAN
  command; the output is an advisory pose.
- **No safety decision**: the planner/safety layer must validate workspace,
  limits and target freshness itself.
- **No YOLO on the Pi 5**: `jcheng_perception_edge`/`core` import no detector
  (enforced by a static test).
- **No fabricated depth/TF**: a failed time match is dropped; the wrist camera
  has no static extrinsic fallback.
- **No vendor `/joint_states` for wrist geometry**: it is a command cache;
  `wrist_tf` publishes `camera_optical_measured` from bus-measured joints +
  URDF FK + hand-eye, and publishes nothing when the bus read fails.
- **No model weights in the repository**: see
  [MODEL_ITERATION.md](docs/MODEL_ITERATION.md) and
  [LICENSE-REVIEW.md](LICENSE-REVIEW.md).
- **No AGPL detector in the runtime**: the JCR-MMR-002 YOLO-World profile is optional,
  non-default and documented only; no weights or brand reference images are
  committed, and any runtime/service use needs legal sign-off or a commercial
  Ultralytics licence (ADR 0005).
- **No runtime `jcheng-interfaces` consumption**: this is an explicit v0.2.0
  contract waiver (2026-11-27), not an adoption. The repository imports no
  `jcheng_interfaces` types; `jcheng_perception_msgs` stays provisional and the
  pin is added when the messages are promoted to the contract repository.

## 9. References and sources

- **Robot structure and calibration**: `jcheng-manipulation` v1.0.0
  - TF tree and `camera_optical_calibrated`:
    [`docs/hardware/tf_tree.md`](https://github.com/JerichoCheng/jcheng-manipulation/blob/main/docs/hardware/tf_tree.md)
  - Wrist hand-eye and optical frame:
    [`docs/hardware/camera_frames.md`](https://github.com/JerichoCheng/jcheng-manipulation/blob/main/docs/hardware/camera_frames.md)
  - Chassis D435i intrinsics/extrinsics (2026-11-20):
    `evidence/calibration/20261120/`
- **YOLO reference**: the vendor `ArmPiUltra` `yolov8_detect` / `yolo_detect`
  (Ultralytics + OpenVINO, `ObjectInfo` publishing). This repository keeps
  "one model per camera + Ultralytics/OpenVINO export" but emits a
  capture-timestamped, ROS-decoupled `Detection2DArray`.
- **`lerobot_piper_local`**: the local copy contains acquisition/camera patches
  and **no YOLO code**; this repository borrows the "configuration-first,
  health-check-first, fail-early" engineering habit and the serial-number/keyed
  camera management. Use the vendor `yolov8_detect` as the YOLO reference.

## 10. Documentation

- [Architecture and threading](docs/ARCHITECTURE.md)
- [Topics and QoS](docs/TOPICS.md)
- [Timestamp and TF contract](docs/TIMESTAMP_AND_TF.md)
- [Fusion and filtering](docs/FUSION.md)
- [Deployment](docs/DEPLOYMENT.md)
- [SAM3 + Qwen advisory client](docs/ADVISOR.md)
- [Model iteration](docs/MODEL_ITERATION.md)
- [Calibration](docs/CALIBRATION.md)
- [Cell/world frame](docs/CELL_FRAME.md)
- [Depth target (Gemini 335L)](docs/DEPTH_TARGET.md)
- [Place slot from a seated tray](docs/SLOT_TARGET.md)
- [Dual-camera servo target](docs/SERVO_TARGET.md)
- [Failure modes](docs/FAILURE_MODES.md)
- [Hardware bring-up record](docs/HARDWARE_BRINGUP.md)
- [Verification evidence](docs/EVIDENCE.md)
- [Acceptance report](ACCEPTANCE.md)
- ADR: [edge/GPU split](docs/adr/0001-edge-gpu-split.md) ·
  [capture-timestamp contract](docs/adr/0002-capture-timestamp-contract.md) ·
  [distance-weighted fusion](docs/adr/0003-distance-weighted-fusion.md) ·
  [D435i single owner](docs/adr/0004-camera-device-ownership.md)

## 11. License

The license review is in progress; this repository has no `LICENSE` and all
rights are reserved. Model weights and third-party inference runtimes remain
under their own licenses; see [LICENSE-REVIEW.md](LICENSE-REVIEW.md).

## 12. Ore scene understanding (offline S1)

The `jcheng_perception_scene` package is a **ROS-free, offline** submodule for
ore/rock instance segmentation, versioned scene state and evidence-labelled
evaluation. It does not join DDS, open devices, read depth or publish motion.

```bash
# Deterministic synthetic ore pile (640x480, 36 scenes + 3 empty)
python3 scripts/ore_scene.py generate-synthetic --out /tmp/ore-data \
  --scenes 36 --empty-scenes 3 --seed 20261127
python3 scripts/ore_scene.py run --dataset /tmp/ore-data --out /tmp/ore-run \
  --config config/ore_scene.yaml
python3 scripts/ore_scene.py selftest --out /tmp/ore-selftest
```

S1 results (2026-11-26, CPU only):

| Data | Scope | mask AP50 | mask AP50-95 | Count MAE |
|---|---|---|---|---|
| synthetic, seed 20261127 | 39 scenes / 600 GT | 0.368 | 0.211 | 6.51 |
| public Mendeley `40_70mm`, held-out | 8 images / 9,208 GT | 0.043 | 0.012 | 793.5 |

The synthetic result verifies the pipeline, not real-ore accuracy. The public
result is a **domain-gap baseline** (the classical baseline under-segments dense
real piles) and is not an acceptance result. No real-ore accuracy is claimed.

Design and evidence:

- [S1 validation report](docs/ORE_SCENE_S1.md)
- [Research](docs/ORE_SCENE_RESEARCH.md) ·
  [Architecture](docs/ORE_SCENE_UNDERSTANDING.md) ·
  [Roadmap](docs/ORE_SCENE_ROADMAP.md) ·
  [Scene representation](docs/SCENE_REPRESENTATION.md) ·
  [Evaluation](docs/ORE_SCENE_EVALUATION.md)
- [Evidence bundle](evidence/ore_scene_s1_20261126/README.md)
