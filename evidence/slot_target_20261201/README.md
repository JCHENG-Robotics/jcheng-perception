# Place-slot measurement from a seated tray — 2026-12-01

> **Status: Partially verified (one seated image, one fixture).** The slot was
> measured from the operator-seated tray with the top Gemini 335L and the
> registered cell frame. The black fixture was re-checked empty in a fresh
> camera-only capture ~45 min later and had not moved at the pixel level. This
> is one measurement, not a repeatability or accuracy claim. No arm motion and
> no gateway command was sent from this repository.

## Why this record exists

The place default `(0.2060, 0.0145)` m, yaw `0.63 deg` is the 2026-12-01
four-corner touch fit. The known-rectangle detector cannot measure the black
fixture itself: its outer contour is convex and it has no usable inner pocket
edge, so the detector returns `right edge is not straight` or a centre-plate
fragment. The fixture was also moved during the earlier pick/place attempts,
and the touch fit inherits the ~2–3 cm TCP/cell bias at the extended pose.

The operator seated the tray by hand in the fixture. The tray is a snug fit,
so the seated tray's top-face edges are the pocket walls. The measurement uses
the near black rim at rim height and the tray's long/far edges at top height,
then applies the known 128 x 86 mm pocket. It never uses the TCP or the arm.

## Setup

| Item | Value |
|---|---|
| Host | `ckw@192.168.5.31:22` (AGX Orin) |
| Camera | Orbbec Gemini 335L, serial `CP2C8630023G` |
| SDK | `pyorbbecsdk2` 2.0.18 / Orbbec SDK 2.7.6, firmware `1.4.60`, USB 3.2 |
| Streams | colour 640x480 @30 `MJPG`; depth 640x480 @30 `Y16`, `D2C_SW` |
| Capture | `depth_capture.py --serial CP2C8630023G`, SDK by serial (not V4L2) |
| Cell frame | `config/cell_piper_x.yaml` (`cell_piper_x_20261130`) |
| Intrinsics | `evidence/calibration_20261130_cell_frame/top_intrinsics_result.json` |
| Tray | white translucent compartment tray, 128 x 86 mm pocket, ~17 mm top |

The capture is the SDK-by-serial path. When both Orbbec cameras are connected
the Gemini 335L colour stream can enumerate as a BA81 raw V4L2 node
(`/dev/video10`); `cv2.VideoCapture` then returns a mosaic. The SDK capture
decodes the MJPG stream and records `color.png`, `depth_raw.npy` and
`meta.json`. The V4L2 `--device` path in `box_target.py` remains for a
single-camera bench; the cell chain uses `--image` on the SDK capture.

## Correction 2026-12-04 — long-side pair constrained by the known 86 mm

The owner confirmed that the tray and the fixture pocket are the same size
(128 x 86 mm, differing only in depth), so the two long pocket walls are
exactly 86 mm apart. The 2026-12-01 free fit measured them **75.2 mm** apart,
which means at least one long side had slipped onto an inner feature; its
midpoint inherited half of that slip.

`slot_from_edges` now takes a `width_midline` (the seated tray's silhouette
centre, back-projected at rim height) for the transverse centre and keeps the
fitted lines for the direction only. The free offsets are still reported
(`measured_width_mm`, `long_pair_bias_mm`) and a pair that sits more than
`--max-size-error` off the tray midline fails closed.

Recorded values after the correction:

| Field | Before | After |
|---|---|---|
| centre (cell) | `(0.19908, 0.00044)` | `(0.19905, 0.00248)` |
| yaw | `0.973 deg` | `0.973 deg` |
| `measured_width_mm` (free fit) | 75.2 | 75.2 (unchanged, still narrow) |
| `width_used_mm` | — | 86.0 |
| `long_pair_bias_mm` | — | -2.04 |

So the transverse centre moved **2.0 mm**; the free fit is still 10.8 mm narrow,
which is why the pair is treated as suspect rather than trusted. This corrects
a known bias, it does not make the fit accurate.

## Method

1. Undistort the colour image with the registered top intrinsics.
2. Project a cell-plane window around the fixture (`--roi`) at top height and
   mask the white/bluish tray (`b - r > 15`, `b >= g - 10`, `b > 110`); the
   largest contour is the tray.
3. Split the contour into the four min-area-rect sides and fit a robust 2-D
   line to each side at top height (`--top-z 0.017`). The two long sides and
   one short side (the far wall) are kept.
4. Fit the black strip's inner edge at rim height (`--rim-z 0.0048`); this is
   the near short wall and avoids the weak near top-face edge.
5. Combine the near line, the two long lines and the far short line with the
   known `--length 0.128` / `--width 0.086` pocket. The centre is half the
   length from the near line and at the midpoint of the two long sides.
6. Fail closed on: fewer than two long sides or one short side, a line with
   fewer than 8 inliers, a line RMS above 2 mm, a measured length/width more
   than 15 mm from the prior, or a centre outside the cell window.

The tray top face measures ~126.4 x 75.2 mm when seated; the 86 mm is the
lower outer wall/step, not the visible top face. The width prior therefore
does not locate the slot: the y is set by the two symmetric long-side
midpoints and the x by the near rim + the 128 mm half-length.

## Result

| Quantity | Value |
|---|---|
| Slot centre (cell) | **`(0.19905, 0.00248, 0.0048)` m** |
| Slot yaw | **`0.973 deg`** |
| Measured length / width | 126.35 / 75.15 mm |
| Near rim line | RMS 0.53 mm, max 1.04 mm, 31 inliers |
| Long sides | RMS 0.80 / 0.84 mm, max 1.60 / 1.79 mm, 47 / 66 inliers |
| Far short line | RMS 0.73 mm, max 1.59 mm, 31 inliers |
| Old touch fit | `(0.2060, 0.0145)` m, yaw `0.63 deg` |
| Delta (old − new) | **+6.9 mm x, +14.1 mm y, −0.34 deg** |

Cross-checks:

- Tray long-side midpoint `y = +0.0009 m` vs black-frame inner-edge midpoint
  `y = -0.0015 m`: 2.4 mm.
- A fresh empty-fixture capture at 20:32 (same day, arm retracted) shows the
  black base's left/right/bottom extents at the same pixels as the seated
  image: left column `x=284`, `y 209..219`; right column `x=334`,
  `y 252..260`; bottom row `y=264`, `x 286..290`. The fixture did not move
  between the seated measurement and the empty re-check at this resolution.
- The old touch fit is +6.9 / +14.1 mm from the camera measurement, the same
  order as the documented TCP/cell bias at the extended pose.

The target is accepted by `jcheng-system`'s
`deploy/piper-cell/target_source.py` colour path and used as
`grasp_mve.py --place-target`. The supervised place with this target
completed all segments; the operator confirmed the tray was **on the rim, not
seated**, with a post-place camera residual of about `+2.4 mm x`, `-4.0 mm y`
and `-3.8 deg` yaw. The residual is in the grasp/transport offset, not the
slot pose: the slot itself was measured with the tray seated.

## Reproduce

```bash
# on the Orin: camera only, no arm
cd ~/jcheng-perception
~/venvs/orbbec/bin/python scripts/depth_capture.py \
  --serial CP2C8630023G --frames 3 --depth-scale 0.8446 \
  --out ~/depth_captures/slot_20261201

# offline on the host
python3 scripts/slot_target.py \
  --image evidence/slot_target_20261201/color.png \
  --meta evidence/slot_target_20261201/meta.json \
  --out /tmp/place_slot.json --preview /tmp/slot_overlay.png
```

The CLI prints the payload and exits non-zero when a gate rejects the fit.

## Files

| File | Content |
|---|---|
| `color.png` | seated-tray SDK capture (the measurement image) |
| `meta.json` | SDK/device/profile/intrinsic/timestamp record |
| `slot_target.json` | measured `jcheng.cell_target.slot_measurement.v1` payload |
| `slot_overlay.png` | fitted long/far/near lines and reconstructed pocket |
| `empty_frame_1201.png` | fresh empty-fixture capture (base-moved check) |
| `empty_frame_meta_1201.json` | capture record for the empty frame |

## Limitations / next

- One seated image, one fixture, one operator placement. No repeatability
  (re-seat the tray N times and compare the centre/yaw spread) and no
  independent metrology.
- The fixture's own pose is not measured directly; the base-moved check is a
  pixel-extent comparison, not a pose measurement.
- The 86 mm width is not used as a locator; if the fixture is laterally
  asymmetric the y could carry 2–3 mm.
- The next place run should close the loop on the tray in the jaws (top or
  wrist camera) before the seat; the open-loop residual is grasp/transport,
  not this slot target. See
  `jcheng-system/deploy/piper-cell/evidence/20261201_late_slot/README.md`.
