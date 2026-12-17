# Seat witness report fields (SCEN-01 draft, E04)

Status: draft, offline only. No camera, robot or DDS access. No result claim.

`scripts/seat_witness.py` builds a `jcheng.perception.seat_witness.v1` record
from an observation JSON and site/QA-frozen tolerances. It reuses the existing
calibration and observation conventions; it does not add runtime contracts.

## Required record fields

| Field | Meaning |
|---|---|
| `trial_id` | formal trial identifier; unique within a batch |
| `captured_at` | capture timestamp with source offset |
| `clock_source` | which clock produced `captured_at` |
| `reference_frame` | declared reference coordinate frame (for example `cell`) |
| `calibration_sha256` | pinned calibration hash used for the observation |
| `raw_frames` | references to raw frames or measurements (allowed shared URI only) |
| `side_view_present` | whether an independent side/second view exists |
| `after_release` | `lateral_mm`, `vertical_mm`, `support`, optional `slipped` |
| `after_retreat` | `lateral_mm`, `vertical_mm`, `support`, optional `slipped` |
| `errors` | machine-readable rejection reasons |
| `verdict` | `seated`, `edge_only`, `lateral_aligned_not_vertical`, `slipped_after_release` or `unknown` |

## Verdict rules

1. Missing trial ID, capture time, clock source, reference frame, calibration
   hash, raw frames, side view or frozen tolerances yields `unknown`.
2. Conflicting observations yield `unknown`.
3. `fixture_edge` support yields `edge_only`.
4. Post-release/post-retreat displacement beyond tolerance or an explicit slip
   flag yields `slipped_after_release`.
5. Lateral error inside tolerance but vertical error outside tolerance yields
   `lateral_aligned_not_vertical` (a distinct non-success class).
6. Only both measurements inside tolerance yields `seated`.
7. `unknown` is never counted as success.

## Site-confirmed fields (E09)

Tolerances (`lateral_mm`, `vertical_mm`), measurement resolution and
uncertainty, named calibration hash, clock source and observation positions are
confirmed on site. Until then the script returns `unknown` for missing
tolerances rather than guessing a pass.

## Synthetic fixtures

`tests/fixtures/seat_witness/` holds one positive (`seated`) and negative /
unknown fixtures for `edge_only`, `lateral_aligned_not_vertical`,
`slipped_after_release`, missing side view, conflicting observations and
unfrozen tolerances. They are synthetic fixtures, not hardware results.
