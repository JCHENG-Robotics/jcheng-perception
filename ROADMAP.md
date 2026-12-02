# jcheng-perception roadmap

> Status: **v0.1.0** as of 2026-12-01. Synthetic, Pi 5, wrist-data-path,
> ADR 0004 aligned-depth, split-edge, the systemd split stack and a single
> dual-view tag run are verified; the supported host/GPU/CI path is Jazzy and
> the legacy Pi 5 edge is frozen on its Humble vendor container. The fixed PiPER X cell frame, TCP, top-camera
> extrinsic and wrist hand-eye are recorded but only **Partially verified**,
> and the planar cell-target solver passes its move check. The top Gemini 335L
> depth target (2026-12-01) is verified offline and live at 2 Hz, with board
> and box repeatability recorded; the translucent reagent tray is not
> measurable in the depth band. The SAM3 + Qwen advisor client and the
> domain-42 uplink relay are offline/local-only and not deployed. Repeatable
> dual-view, multi-pose accuracy and motion integration are not verified.

## Current state

| Item | State | Evidence |
|---|---|---|
| Core packages, synthetic pipeline and simulation | Complete (2026-11-23) | `tests/`; `scripts/simulate_pipeline.py` |
| Pi 5 ARM64 build and synthetic end-to-end | Complete (2026-11-23) | 6.2/6.3 Hz, match 99.4%, 48 ms |
| Wrist Aurora real data path | Complete (2026-11-23) | `docs/HARDWARE_BRINGUP.md` |
| Bus-measured wrist TF | Complete (2026-11-24) | 1000+ reads, 0 failures; `camera_optical_measured` |
| Single static-pose table-plane check | Complete (2026-11-24) | z difference 1.1 mm, tilt 1.21°, RMS 0.61 mm |
| Cross-machine real-YOLO detection path | Complete (2026-11-24) | 16 detections, capture stamp preserved; run on the earlier split camera topology |
| Aligned external depth (ADR 0004) | Complete (2026-11-24) | `armpi-ext-cam.service` disabled; `armpi-rs-depth.service` owns the D435i with colour + aligned depth; `evidence/hardware_20261124_adr0004/` |
| Split edge (per-camera ingress + fusion) | Complete (2026-11-24) | Static run 4: cross-view 1.55 mm; fusion max/p95/final 2.14 / 1.64 / 1.96 mm; `evidence/hardware_20261124_split_edge/` |
| Dual-view tag run 9 | Complete, single run (2026-11-24) | 240 external + 195 wrist observations / 60 s; cross-view 3.37 mm; fused p95 3.78 / final 1.19 mm; `evidence/hardware_20261124_dualview/` |
| Dual-view repeatability | In progress | Run 10 wrist depth reader wedged at 7.5 s; full 60 s window not repeatable |
| D435i depth-missing recovery | Documented (2026-11-25) | `docs/FAILURE_MODES.md` §4.1 |
| Systemd split stack (2 ingress + fusion + TF units) | Complete (installed 2026-11-25; static deploy tests 2026-11-30) | `deploy/systemd/`; `tests/test_systemd_deploy.py` (22 tests) |
| Jazzy-only build (host/GPU/CI) | Complete (2026-12-02) | CI `ros-build-jazzy`; `deploy/Dockerfile.gpu`; Humble edge job retired |
| SAM3 + Qwen advisor client | Complete offline + two-frame HTTP smoke (2026-11-26); **not deployed** | `docs/ADVISOR.md`; capacity ~0.52 req/s, p50 4.44 s |
| `jcheng-interfaces` v0.2.0 runtime adoption | Explicit waiver (2026-11-27) | No `jcheng_interfaces` imports; provisional message package |
| Multi-pose and moving-target accuracy | Not started | — |
| Fixed-cell registry and measured cell frame | Partially verified (2026-11-30): 4 touch points, fit RMS 4.7 mm, leave-one-out max 8.83 mm (5 mm gate missed) | `config/cell_piper_x.yaml`; `docs/CELL_FRAME.md`; `evidence/calibration_20261130_cell_frame/` |
| Top-camera extrinsic and intrinsics | Partially verified (2026-11-30): PnP RMS 0.204 px, board-plane RMS 0.293 mm, held-out max 0.577 mm | `evidence/calibration_20261130_cell_frame/top_extrinsic_result.json`, `top_intrinsics_result.json` |
| Wrist intrinsics and hand-eye | Partially verified (2026-11-30): intrinsics RMS 0.117 px; TSAI 3.12 mm max / 1.28 mm RMS spread, 25.5° measured optical axis | `evidence/calibration_20261130_cell_frame/wrist_intrinsics_result.json`, `handeye_result.json` |
| TCP offset | Measured 150 mm flange-to-fingertip, **Unverified** (non-URDF gripper) | `config/cell_piper_x.yaml`; `evidence/calibration_20261130_cell_frame/` |
| Planar cell-target solver (top camera) | Complete, single-board validation (2026-11-30): 1.5 mm vs independent top PnP; static repeatability floor | `scripts/cell_target.py`; `evidence/cell_target_20261130/` |
| Top Gemini 335L depth target | Verified, offline + live (2026-12-01): board 0.3 mm x / 0.5 deg yaw / 1.1 mm height vs PnP; translucent box 2.3 mm p95 x/y, 0.4 mm height, 2 deg yaw over 10 frames; 0.8446 cell-consistent scale | `scripts/depth_target.py`; `docs/DEPTH_TARGET.md`; `evidence/depth_target_20261201/`; `evidence/depth_board_check_20261201/` |
| Depth top-face yaw refinement | Complete (2026-12-01): side-wall RANSAC cuts the box yaw std from 2.08 to 0.24 deg; opaque board keeps the seed path | `evidence/depth_topface_20261201/` |
| Whole-table tray search (seedless) | Complete (2026-12-01): filled-footprint correlation over the rectified cell plane; worst edge RMS 0.74 mm; a 2.40 mm table false positive was rejected | `scripts/box_target.py`; `evidence/box_detector_20261201_live/` |
| Depth target ROS node | Live on the Orin (2026-12-01): 2.0 Hz, 20 frames, 0.40 deg yaw std, 1661-byte payload on `/perception/cell_target` (domain 42) | `scripts/depth_target_node.py`; `evidence/depth_target_node_20261201/`; `deploy/orin/` |
| Translucent reagent-tray depth | **Limitation** (2026-12-01): the tray top is transparent in the depth band and the SDK returns the internal compartment grid; the MVE size gate rejects the depth payload and uses the colour known-rectangle path | `docs/DEPTH_TARGET.md`; system `deploy/piper-cell/evidence/20261201_depth_target_dry_run/` |
| Seated-tray place-slot measurement | Partially verified (2026-12-01): slot `(0.19908, 0.00044)` m, yaw `0.973°`, rim 4.8 mm; one seated image; the empty fixture was unchanged at the pixel level ~45 min later | `scripts/slot_target.py`; `docs/SLOT_TARGET.md`; `evidence/slot_target_20261201/` |
| Domain-42 uplink relay (camera copy) | Complete, local Jazzy only (2026-11-30) | `docs/RELAY.md`; 7 config + 3 two-context tests; real Pi/laptop topology Unverified |
| Motion integration through `jcheng-system` | Not started | — |
| Ore scene understanding S0 (research/architecture/interface) | Complete (2026-11-26) | `docs/ORE_SCENE_*.md`, `docs/SCENE_REPRESENTATION.md` |
| Ore scene understanding S1 (offline instance segmentation) | Complete, offline only (2026-11-26) | `evidence/ore_scene_s1_20261126/`; synthetic verified, real-ore accuracy Unverified |
| Ore S1.5 deep segmentation backend (SAM 2 / MobileSAM) | Planned | — |
| Real-ore accuracy / depth / multi-view / grasp | Not started | — |

## Milestones

| Milestone | Scope | State | Exit criterion | Evidence |
|---|---|---|---|---|
| M0 | Core, synthetic scene, offline simulation | Complete (2026-11-23) | Tests + simulation pass | `docs/EVIDENCE.md` |
| M1 | Pi 5 ARM64 + wrist real data path | Complete (2026-11-23) | 4 packages; wrist stream and mock detection | `docs/HARDWARE_BRINGUP.md` |
| M2 | Wrist TF and table-plane geometry | Complete, single pose (2026-11-24) | Bus TF at 10 Hz; table plane within 2 mm / 2° | `evidence/hardware_20261124_drift_verify/` |
| M3 | Cross-machine YOLO detection path | Complete (2026-11-24) | Capture stamp preserved; latency measured | `docs/EVIDENCE.md` |
| M4 | Aligned external depth and dual-view metric observations | Complete (2026-11-24) | Depth/colour aligned; non-zero match rate; single dual-view run | `evidence/hardware_20261124_adr0004/`, `evidence/hardware_20261124_dualview/` |
| M4.1 | Dual-view repeatability | In progress | A repeatable 60 s dual-view window; no wrist-depth wedge | Run 10 (wrist depth wedged at 7.5 s) |
| M5 | Multi-pose and moving-target accuracy | Not started | Fixed-target error and tracking error within declared bounds | — |
| M6 | Supervised integration with the system/planner | Not started | Advisory pose consumed under `jcheng_safety`/`jcheng_motion`; no direct motion | — |

## Next

1. **M4.1 — repeat the dual-view window.** Run 9 produced a 60 s dual-view
   result, but run 10 shows the wrist depth DDS reader can still wedge. Stabilize
   the per-camera ingress before claiming repeatability.
2. **M5 — multi-pose accuracy.** Repeat the table-plane and tag checks across
   several arm poses before any motion integration.
3. **M6 — motion integration.** Route the advisory pose through
   `jcheng_safety`/`jcheng_motion`; this repository never commands motion.
4. **Close the fixed-cell calibration.** The 2026-11-30 cell frame misses the
   proposed 5 mm hold-out gate (8.83 mm leave-one-out max), so re-measure with
   more touch points or have the operator accept a documented threshold. The
   cell-target solver needs a fresh board move for an independent sample, and
   the uplink relay needs the real Pi/laptop topology plus a systemd unit
   before it can be called deployed.
5. **Harden the depth target.** The 2026-12-01 depth path is live at 2 Hz and
   repeatable on the board and the lidded box, but the translucent reagent tray
   is not measurable in the depth band and the scale root cause is unknown. Add
   a contracted `CellTarget` message (the JSON transport is temporary), keep the
   colour fallback, and validate the node on the real cell before an MVE uses it
   without an operator.

## Ore scene understanding track

This is a separate offline track; it does not change the M0–M6 runtime milestones
above and adds no DDS, device, depth or motion path.

| Stage | Scope | State | Exit criterion / evidence |
|---|---|---|---|
| S0 | Research, architecture, scene representation, interface design | Complete (2026-11-26) | Five Chinese design docs + S1 report; no contract change |
| S1 | Offline ore instance segmentation baseline | Complete, offline (2026-11-26) | 93 tests at S1 (142 on current main); selftest; synthetic AP50 0.368; public 40_70mm AP50 0.043 (domain-gap baseline) |
| S1.5 | SAM 2 / MobileSAM comparison on 6 GB | Planned | License/VRAM/AP parity; no weights in git |
| S2 | Visible 3D geometry (depth + TF) | Planned | Depth alignment + geometry repeatability; thresholds TBD by Board |
| S3 | Scene graph / scene state v2 | Planned | Evidence-backed relations, schema v2, density-safe runtime |
| S4 | Multi-view instance association | Planned | Association P/R/F1 with ambiguity, no forced IDs |
| S5 | Active perception / NBV | Planned | Simulation/offline first; advisory only |
| S6 | Grasp affordance | Planned | Offline/simulation; 5-DoF constraints; no motion |
| S7 | Applications / Learning / Benchmark integration | Planned | Contract proposal approved; offline end-to-end |
| S8 | Real ore sorting closed loop | Not started | Safety review + per-session authorization; `ExecuteMotion` only |

Start here: [`docs/ORE_SCENE_S1.md`](docs/ORE_SCENE_S1.md), then
[`docs/ORE_SCENE_ROADMAP.md`](docs/ORE_SCENE_ROADMAP.md).

## Out of scope

- Motion control, `cmd_vel`, joint or gripper commands.
- Safety decisions: workspace, limits and target freshness are the
  planner/safety layer's responsibility.
- Running YOLO on the Pi 5.
- Shipping model weights or vendor code.
- Opening camera devices: the vendor driver remains the single device owner.

## Dependencies

- `jcheng-interfaces`: **not consumed at runtime yet** (explicit v0.2.0 waiver,
  2026-11-27). The repository imports no `jcheng_interfaces` types; the
  perception message package is provisional and will be promoted to the contract
  repository. Add the pin when that promotion happens.
- `jcheng-system` for domain isolation, telemetry mirroring and the planner
  interface.
- Every hardware run requires separate, explicit operator authorization.
