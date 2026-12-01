# Known-rectangle tray detector — live camera-only check, 2026-12-01

> **Status: Partially verified (live camera, five frames across four
> placements, no arm motion).** The live `/dev/video6` path (capture,
> undistort, plane homography, edge fit) works on the Orin. The detector can
> run **with** an operator seed (local refinement) or **without** one
> (whole-table search); the no-seed search recovered the recorded pose and
> three live placements on the same day. This is **not** a metrology claim:
> the cell -> camera transform is `Partially verified` and no independent
> reference was measured.

## Input

| Item | Value |
|---|---|
| Device | `/dev/video6`, Orbbec Gemini 335L colour, 640 x 480 MJPG, on the Orin |
| Intrinsics | `../calibration_20261130_cell_frame/top_intrinsics_result.json` |
| Cell registry | `config/cell_piper_x.yaml`, `cell_piper_x_20261130` (sha256 `74ec5a7b…`) |
| Rectangle | 128 x 86 mm top face, height 0.017 m |
| Recorded seed | cell `(0.2094, 0.1288)` m, yaw `1.48 deg` |
| Frames | `top_live_1201.png` 14:44 CST; `top_live_moved_1201.png` 15:06 CST; `top_live_search_1201.png` 15:12 CST |

## Result 1 — the recorded seed is stale (14:44 live)

Documented command (recorded seed), 10 live frames:

```bash
python3 scripts/box_target.py --device /dev/video6 --frames 10 \
  --expected 0.2094 0.1288 1.48 --json
```

All 10 frames were rejected (`box_target_recorded_seed.log`). Rejections:

- right/far edge not straight: RMS 12.2–13.7 mm, max 24.0–28.1 mm (4 frames);
- edges not perpendicular: −6.2 to −8.2 deg (3 frames);
- right edge inliers 15/43 (1 frame);
- measured centre moved 22.2 / 22.1 mm from the seed, over the 20 mm bound
  (2 frames — these are the frames that found the tray edge but exceeded the
  shift bound).

The tray had moved since the pick measurement: projecting the recorded seed
landed at about (387, 222) px; the tray was at about (447, 238) px. The black
place frame still projected to its recorded position (~317, 231 px) and
appeared there, so the camera did not move — the tray was moved by hand.

## Result 2 — seeded live detection at the 14:44 placement

Offset seed (13 mm / 5.6 deg from the measured pose) so the result cannot be a
copy of the seed:

```bash
python3 scripts/box_target.py --device /dev/video6 --frames 10 \
  --expected 0.240 0.205 -10 --json
```

| Quantity | Value |
|---|---|
| Centre (cell) | `(0.249229, 0.214212, 0.01700)` m |
| Yaw | `-4.406 deg` |
| Seed shift | `13.04 mm / 5.59 deg` |
| Far / right edge inliers | 52 / 58 |
| Edge RMS / max (worst) | `0.642 mm / 1.222 mm` |
| Reprojection RMS | `0.291 px` |
| Spread over 10 frames | p95 `0.421 mm`, max `0.425 mm` |
| CLI time (10 frames) | `1.94 s` including Python/OpenCV start and 0.5 s first-frame warm-up |

## Result 3 — whole-table search, no operator seed

The CLI now runs without `--expected`. It rectifies the cell plane into a
1 mm/px bird's-eye view, correlates a bank of 5 deg rotated **filled** 128 x 86
mm footprints, keeps bright candidates, sweeps the seed yaw by 0, +-10, +-20
and +-30 deg and refines each with the known-rectangle edge fit. The first
candidate that passes the edge gates wins. The seeded mode is unchanged.

```bash
python3 scripts/box_target.py --device /dev/video6 --frames 1 --json
```

The tray was moved by the operator between checks. The no-seed search found it
at every placement:

| Frame | Placement (cell) | Search result | Edge RMS | Score |
|---|---|---|---|---|
| `../box_pose_20261201/top_box_1201.png` (recorded) | `(0.2094, 0.1288)`, 1.48 deg | `(0.20741, 0.12857)`, 0.67 deg | 0.736 mm | 0.663 |
| `top_live_1201.png` (14:44) | `(0.2492, 0.2142)`, −4.4 deg | `(0.24856, 0.21460)`, −5.00 deg | ~0 (seed-lock) | 0.663 |
| `top_live_moved_1201.png` (15:06) | `(0.2035, 0.1020)`, ~−0.5 deg | `(0.20386, 0.10194)`, −1.18 deg | 0.686 mm | 0.501 |
| `top_live_search_1201.png` (15:12, Orin) | `(0.2036, 0.1017)`, ~−1.0 deg | `(0.203574, 0.101732)`, −1.035 deg | 0.501 mm | 0.465 |
| `top_live_final_1201.png` (15:2x, Orin) | `(0.2036, 0.1017)`, ~−1.0 deg | `(0.204426, 0.101846)`, −1.028 deg | 0.546 mm | 0.482 |

The 15:2x check first returned a false fit at `(0.2088, −0.2161)` m, yaw
`89.9 deg`, worst edge RMS `2.40 mm` — a crisp table/reflection rectangle that
outranked the tray candidate on the first-success rule. The search now
evaluates every candidate, prefers the highest filled-footprint score, and
applies a search-level **1.5 mm worst-edge-RMS gate and a 30-inlier minimum**;
the false fit is rejected and the tray is returned at 0.55 mm. The 15:12
paired target is unchanged (`(0.203574, 0.101732)`, inliers 53/52).

The 15:12 Orin run (`box_target_search_1201.json`) is the paired target for
the pick/place dry-run: centre `(0.203574, 0.101732)` m, yaw `−1.035 deg`,
inliers 53/52, edge max 1.158 mm, reprojection 0.215 px; the CLI took
**2.18 s** for the single off-line frame (or 2.97 s including the live camera
open/first frame).

The tray moved about 85 mm in y between 14:44 and 15:06; the search recovered
it without a seed or a recorded-pose prior. That is the point of the mode: the
chain is not tied to the 2026-12-01 pick pose.

## Seed-lock limitation (important)

Running with the measured pose as the seed (`--expected 0.249 0.214 -4.4`)
returns the seed **exactly** (`box_target_live_actual.json`: centre shift
`2e-13 m`, edge RMS `7e-14 m`, reprojection `1e-13 px`). This is not infinite
precision. `_sample_edge` selects integer-pixel gradient offsets; when the seed
edges lie within the same pixel offset as the true edges, every selected sample
is collinear with the seed's projected edge, so the line fit reproduces the
seed line. Any exact-seed result means "the edge is within about 1 px of the
seed", not "the pose was independently measured". The search result can show
the same effect when the coarse seed lands on the edge (the 14:44 row above).
Use a deliberately offset seed or an independent reference for a real check.

## Limitations

- No independent metrology (touch points or a measured target). The
  cell -> camera transform is `Partially verified`; the search's absolute pose
  inherits that. The recorded-frame search is 2 mm from the recorded pose.
- The search assumes the 128 x 86 mm tray top face at 0.017 m. A different
  object, height or a partially occluded top face is out of scope. A coarse
  yaw bias larger than 30 deg would defeat the seed sweep.
- The search is stricter than the core detector: worst edge RMS must be at
  most 1.5 mm and each edge needs at least 30 inliers. A weak or partial fit
  is rejected rather than returned; this is what removes the 15:2x table false
  positive. A genuine tray under very low contrast can be rejected too.
- Default search window is cell `x 0.05..0.40`, `y -0.30..0.30` m. Widen it
  with `--search-region`; the arm reach and the MVE workspace remain the hard
  bound, not the detector.
- A multi-frame live run assumes a static tray. One 10-frame run taken while
  the operator was moving the tray reported a 319 mm spread; use `--frames 1`
  for a one-shot target or keep the tray still.
- The live frames include a person at the table edge; the arm did not move for
  these checks (camera only).
- The stamp is processing time, not camera capture time.

## Files

| File | Content |
|---|---|
| `top_live_1201.png` | Live frame, 14:44 CST, tray at `(0.2492, 0.2142)` |
| `top_live_moved_1201.png` | Live frame, 15:06 CST, tray at `(0.2035, 0.1020)` |
| `top_live_search_1201.png` | Live frame, 15:12 CST, the paired search input |
| `top_live_final_1201.png` | Live frame, 15:2x CST, the false-positive regression case |
| `box_target_recorded_seed.log` | Recorded-seed run: all 10 frames rejected |
| `box_target_live_offset.json` | Seeded offset result at the 14:44 placement |
| `box_target_live_actual.json` | Measured-pose seed run; seed-lock example |
| `box_target_search_1201.json` | No-seed search on the paired 15:12 frame |

## Next

1. Measure at least five placements independently (touch points or a metrology
   target) before treating any of these poses as hardware-verified. The search
   now covers arbitrary placements; the missing piece is the reference.
2. Feed the search JSON into the MVE (`--box-target`) and run the supervised
   execution only under a separate per-session authorization.
3. Do not report a seed-locked 1e-13 spread as measurement precision.
