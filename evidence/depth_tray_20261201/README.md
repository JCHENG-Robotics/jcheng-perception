# Reagent tray — depth vs colour measurement (2026-12-01)

> **Status: Inconclusive for the depth target; the colour known-rectangle
> gives the usable pose.** The 128 x 86 mm white translucent compartment tray
> was placed in the cell and captured (10 frames). The depth stream sees
> **through the tray's top**: the top-face detector locks onto the internal
> compartment grid (or the neighbouring black fixture), and its 10-frame
> result is not repeatable (yaw std 33 deg, footprint 53-92 mm, height
> 14-42 mm). The colour known-rectangle detector measures the outer 128 x 86
> rectangle at cell `(0.3482, -0.0052)` m, yaw `2.05 deg` (edge RMS 0.66 mm,
> reprojection 0.30 px). The MVE's depth gate correctly rejects the tray's
> depth payload.

## 1. Setup

| Item | Value |
|---|---|
| Host | AGX Orin, `ckw@192.168.5.31` |
| Camera | Orbbec Gemini 335L, serial `CP2C8630023G`, `D2C_SW` |
| Capture | 10 frames, `2026-12-01T10:14:30Z` |
| Depth scale | 0.8446 (`config/cell_piper_x_depth.yaml`) |
| Object | white translucent compartment tray, 128 x 86 x 17 mm (operator dimensions; the same object as the 2026-12-01 pick evidence) |
| Scene | tray on the table below the black place fixture; arm parked, no motion |
| Colour detector | `scripts/box_target.py` (known rectangle 128 x 86 x 17, whole-table search + seeded refinement) |
| Depth detector | `scripts/depth_target.py` / `scripts/depth_repeatability.py` |

The raw colour frame is **not** committed (it contains a bystander); the tray
crop (`tray_crop_1201.png`) is the table region only.

## 2. Depth result (negative)

The tray's plastic top is transparent in the depth band: at the tray centre
the depth returns the table (`z ~1 mm`), not the top. The only returns are
the compartment walls/ridges at ~17 mm and the black fixture behind the tray.

- With the full cell ROI, the detector picks the **black fixture**:
  `(0.4195, 0.0234, 0.0389)` m, yaw `-81.3 deg`, `70.2 x 24.5 mm`,
  height 38.9 mm (`top_edge`), not the tray.
- With a tray-only ROI (`x 0.33..0.40`, `y -0.03..0.06`), the detector locks
  onto the **internal grid**: frame 9 is
  `(0.3732, 0.0270, 0.0177)` m, yaw `3.85 deg`, `54.5 x 38.6 mm`, fill 0.57,
  boundary RMS 8.1 mm (`top_edge`). That is the compartment grid, not the
  128 x 86 outer footprint.
- 10-frame repeatability on that ROI:

| Metric | Value |
|---|---|
| Yaw mean / std / range | -43.0 / **33.3** / 91.6 deg |
| Centre std x / y / z | 14.5 / 8.5 / 11.9 mm |
| Footprint length / width | 75.0 / 45.1 mm (std 15.7 / 9.3) |
| Height | 32.5 mm (std 11.9; range 13.8-41.6) |
| Fill | 0.45 (std 0.20) |
| Yaw sources | `top_edge` 9 frames, `seed` 1 frame |

The detector jumps between the grid patch and the fixture edge; the tray is
**not a usable depth top-face target**. The raw frames and the per-frame
results are in `depth_frames_1201.npy` / `depth_repeatability_grid_1201.json`;
the frame-9 payload is `depth_target_grid_1201.json`.

## 3. Colour result

The whole-table search (`--search-region 0.05 -0.30 0.55 0.30`) found a tray
candidate at `(0.3469, -0.0045)` m, yaw `0.86 deg`, score 0.551, but the
search-stage edge RMS is ~0 (the coarse candidate, not an edge fit). Seeded
with that candidate, the local refinement measures the outer rectangle:

| Field | Value |
|---|---|
| Centre | `(0.3482, -0.0052, 0.0170)` m |
| Yaw | `2.05 deg` |
| Footprint | 128 x 86 mm (the known size, used by the detector) |
| Edge RMS / max | 0.66 / 1.23 mm |
| Reprojection RMS | 0.30 px |
| Inliers | 58 / 46 (two long edges) |
| Seed shift | 1.52 mm, 1.19 deg |

`colour_target_seeded_1201.json` is the `CellTarget`-shaped payload;
`colour_search_1201.json` is the search-stage candidate.

## 4. Depth vs colour difference

| Source | Centre (m) | Yaw |
|---|---|---|
| Colour seeded (outer 128 x 86) | `(0.3482, -0.0052)` | 2.05 deg |
| Depth grid, frame 9 (internal 54 x 39) | `(0.3732, 0.0270)` | 3.85 deg |
| Difference | `(+25.0, +32.3)` mm | +1.80 deg |

The depth difference is one frame of an unstable measurement (yaw std 33 deg
over 10 frames); it is **not** a comparable pose estimate. The two detectors
are also measuring different things: the colour detector fits the outer
128 x 86 rim (using the known size), the depth detector fits the internal
compartment grid (54 x 39). The colour pose is the usable one.

## 5. Consequence for the MVE depth source

The tray's depth payload is rejected by
`deploy/piper-cell/target_source.py` (system repo) with
`depth target size 0.054 x 0.039 m is outside [0.050, 0.300]` before any
gateway call. That is the intended fail-closed behaviour: the grid is not
the tray. The colour target plans the seven pick/place segments at the tray's
new pose (recorded in the system evidence
`deploy/piper-cell/evidence/20261201_depth_target_dry_run/`); it is the
colour path, not a depth result.

The usable **depth** target remains the translucent lidded box
(`evidence/depth_topface_20261201/`, 0.24 deg yaw over 10 frames) and the
opaque board (seed, 0.41 deg). For this reagent tray, use the colour
known-rectangle, or put an IR-opaque fiducial/cover on the top before a depth
measurement.

## 6. Reproduce

```bash
# capture (Orin, camera free):
~/venvs/orbbec/bin/python scripts/depth_capture.py --frames 10 \
  --out ~/depth_captures/20261201_tray_reagent --depth-scale 0.8446

# depth: full ROI picks the fixture; the tray ROI picks the grid
python3 scripts/depth_target.py \
  --depth evidence/depth_tray_20261201/depth_frames_1201.npy \
  --meta evidence/depth_tray_20261201/meta_1201.json --roi 0.33 0.40 -0.03 0.06 --json
python3 scripts/depth_repeatability.py \
  --capture evidence/depth_tray_20261201 --roi 0.33 0.40 -0.03 0.06 --json

# colour:
python3 scripts/box_target.py --image <colour frame> \
  --search-region 0.05 -0.30 0.55 0.30 --json
python3 scripts/box_target.py --image <colour frame> \
  --expected 0.3469 -0.0045 0.86 --json
```

## 7. Files

| File | Content |
|---|---|
| `depth_frames_1201.npy` | 10 aligned depth frames, uint16 raw units |
| `meta_1201.json` | capture meta (SDK, profiles, intrinsics, timestamps) |
| `depth_target_grid_1201.json` | tray-ROI depth payload, frame 9 |
| `depth_repeatability_grid_1201.json` | 10-frame tray-ROI results and summary |
| `colour_search_1201.json` | whole-table search candidate |
| `colour_target_seeded_1201.json` | seeded colour measurement (the usable pose) |
| `tray_crop_1201.png` | tray crop of the colour frame (no bystander) |
