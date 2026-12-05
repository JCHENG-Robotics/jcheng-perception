# 9+3 study runbook (top-camera plane + lateral correction)

Field runbook for the study defined in `TOP_CALIB_MULTIPOINT.md` §0. Two
sessions: (1) collect, (2) analyse, validate and apply. Nothing in session 1
changes a calibration value.

## 0. Preconditions (check before touching the arm)

- The cell is clear; the operator is at the cell for the whole session.
- `teach_guard` running, gateway up (`HTTP 200` on `/health`), safety not
  latched. If it is `STOP_LATCHED`, the operator authorises the reset first
  (a real-machine step; note that the motors stay disabled until the next
  motion).
- The tray is the same 128 x 86 mm tray, same side up, with the four 39.4 mm
  blocks available as the riser (157.6 mm).
- Nothing on the bracket, the arm base or the table datum has moved since
  2026-11-30 (otherwise the whole study is void).

## 1. Positions

Twelve positions, all inside the reachable area. Exact placement does not
matter - the truth comes from the wrist fit - but the **spread** does.

| id | role | height | approx cell (x, y) m | why |
|---|---|---|---|---|
| F1 | fit | flat | (0.19, -0.12) | near-slot, -y |
| F2 | fit | flat | (0.19, +0.12) | near-slot, +y |
| F3 | fit | flat | (0.27, 0.00) | centre |
| F4 | fit | flat | (0.35, -0.15) | far, -y corner |
| F5 | fit | flat | (0.35, +0.15) | far, +y corner |
| F6 | fit | flat | (0.31, 0.00) | far, centre |
| R1 | fit | riser | (0.22, 0.00) | second height, near |
| R2 | fit | riser | (0.30, +0.10) | second height, +y |
| R3 | fit | riser | (0.30, -0.10) | second height, -y |
| V1 | validation | flat | (0.24, -0.18) | unseen, -y |
| V2 | validation | riser | (0.26, +0.06) | unseen, second height |
| V3 | validation | flat | (0.33, +0.04) | unseen, centre |

Two heights are essential: at one height the plane height is degenerate with a
lateral translation, so nine flat positions would still not identify it.

## 2. Per position

1. Place the tray (flat) or the tray on the four-block riser, at roughly the
   listed spot. Do **not** move it again until step 5.
2. Hover the follower over the tray with the wrist camera looking down, and
   keep the pose inside the fitted band: **j2 67-88 deg, j4 57-89 deg**. Read
   the six joints from the bus (`/home/ckw/tmp/read_state.py`).
3. Capture both frames while the arm holds still:
   - top: `depth_capture.py --serial CP2C8630023G --out <dir> --frames 5`;
   - wrist: `depth_capture.py --serial CV2F861000LH --out <dir_wrist> --frames 5`.
4. Compose the sample (one call per position):

   ```bash
   python3 scripts/study_sample.py --manifest evidence/study_<date>/samples.yaml \
     --id F1 --role fit \
     --top-image <dir>/color.png --wrist-image <dir_wrist>/color.png \
     --seed <rough x y> --joints "<j1..j6>" \
     --tray-height-m 0.044        # 0.2016 for R1-R3 and V2
   ```

   The tool refuses when the wrist pose is outside the fitted band, when either
   fit fails, or when the two truths disagree by more than 40 mm (the tray
   moved between the captures). It prints the disagreement, which is the
   quantity under study.
5. Only then move the tray to the next position.

## 3. Abort rules

- Any refusal (outside band / fit failed / disagreement) means: fix the setup
  and repeat that position. Do not hand-edit the manifest.
- If a position cannot be reached with the wrist inside the band, drop it and
  note why; the study needs 9 fit points that satisfied the gates.
- Any motion that latches `UNKNOWN` or `STOP_LATCHED` ends the session: the
  latch is cleared only by the operator, and the arm sags while latched.

## 4. Analysis (session 2)

```bash
python3 scripts/top_calib_multipoint.py \
  --samples evidence/study_<date>/samples.yaml --truth-sigma-mm 5 \
  --out evidence/study_<date>/report.json
```

Prerequisite still to implement: the analysis must **fit the plane height
together with the lateral model**. Each sample records `tray_height_m` and
`top_height_m`, so the expected shift `(h_used - tray_height) * d_xy / d_z` is
known per sample and the residual height offset becomes a fitted parameter.
Until that lands, the report compares translation vs similarity at a single
height and cannot identify the height - do not apply its `view_bias` result.

## 5. Decision

| report | action |
|---|---|
| translation, validation passes | one `view_bias` offset for the top edge |
| similarity, validation passes | new `view_similarity` block + `shift_target` change (code, not config) |
| inconclusive | record it; do not correct anything; the next lever is more or better truth (pinned plate) |

Any change needs a CHANGELOG entry, the evidence path and the date, and the
baseline matrix stays untouched.

## 6. What this does not fix

- The depth channel's `depth_scale = 0.8446` metric error (2026-12-05 record):
  separate task, belongs to `cell_piper_x_depth.yaml`.
- The y-side behaviour during release (place residual -22 mm): needs its own
  experiment, not this study.
