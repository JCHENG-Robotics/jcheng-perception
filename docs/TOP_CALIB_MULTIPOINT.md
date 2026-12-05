# Multi-point top-camera calibration (beyond the single-point bias)

`config/cell_piper_x.yaml` currently carries a **single-point** `view_bias`
of `+27 mm` on cell x (`calib_top_x_bias_20261204`, one sample, x ≈ 0.348 m).
That is enough to pick at the point it was measured at, but it cannot answer
whether the error is a constant offset or grows with position. This procedure
answers that, and produces the numbers to replace or confirm the bias.

## 0. The agreed study (2026-12-05)

- **Two tray heights in the fit.** 6 fit positions with the tray flat on the
  table (top 44 mm) and 3 with it on a riser (the four 39.4 mm blocks,
  top 201.6 mm): at a single height the plane height `h` is degenerate with a
  lateral translation, so `h` is fitted *together with* the lateral model
  instead of being fixed first. The 3 validation positions are split across
  both heights.
- **9 fit positions + 3 validation positions.** The validation points are
  never used in the fit; they are scored by `evaluate_holdout` and can veto a
  model (`role: validation` in the manifest).
- **Reference measurement: multi-pose wrist chain** (2026-12-03 package,
  held-out 4.5/2.4/7.0 mm), plus **independent physical references where
  available** (the seated slot, and near-slot touch points where the URDF FK
  is good to ~5 mm; *not* touches at extended arm poses).
- **Baseline stays.** No global correction is deployed until the study
  decides. The 2026-12-04 `+27 mm` `view_bias` is removed; the camera matrix
  is the untouched measurement.
- **`inconclusive` is a valid answer.** A report that says the data cannot
  separate a translation from a similarity is a result, not a failure.
- Real-machine motion only when the safety conditions for the session are
  met; until then, offline analysis and static measurement.

## 1. What it decides

| fitted model | meaning | what goes into the config |
|---|---|---|
| `translation` | constant offset, valid everywhere | replace `view_bias.offset_m`, keep one sample per working point for `samples:` |
| `similarity` | the error grows with distance from the camera's ground principal point (scale/rotation) | the registry has **no** block for this yet; a schema + emitter change is required |
| `inconclusive` | the points disagree with every model | nothing — check the truth points and the seeds |

The rule in `recommend()` is conservative: a translation is called adequate
only when its worst residual is ≤ 3 mm **and** the similarity fit shows a
scale within ±2 % and a rotation within ±0.5°.

## 2. Truth sources, best first

1. **`seated_slot`** — the tray seated in the known slot
   (`(0.19908, 0.00044)` m, wrist-derived). The cell registry already treats
   that as independent truth.
2. **`touch_point`** — a contact point measured with a slow touch and read
   from the bus (not from `/joint_states`).
3. **`wrist_view`** — a wrist-camera known-rectangle fit of the same tray,
   which is the primary reference for the 9+3 study. One image + the six bus
   joints at capture:

   ```bash
   python3 scripts/wrist_tray_truth.py --image wrist.png \
     --joints "0,80,-70,88,0,0" --seed 0.22 0.01 --height 0.044 --json
   ```

   It composes `cell -> base_link @ FK(wrist chain) @ flange -> camera`, uses
   the 2026-12-03 working-range package, and warns when j2/j4 leave the fitted
   band (67-88 / 57-89 deg). The seed is only a starting point (the top
   camera's rough pose is fine); the wrist image is the measurement.
4. **`ruler`** — last resort; write down what was measured from what datum.

A point is only as good as its truth: two views of the top camera are **not**
independent, and a target that came from the top camera is circular (this is
why the 2026-12-04 16:0x place check could not disprove the 27 mm).

## 3. Collect samples

Place the tray (same tray, same side up) at **4–6 positions** that cover the
working area — at least x ≈ 0.21, 0.28, 0.35 and both signs of y. For each
position: capture a top frame, then run the collector, which measures the
**raw** pose and appends the pair to the manifest.

```bash
# 1) capture on the cell host (the colour stream must come from the SDK)
/home/ckw/Projects/piper-collection/bin/camera_owner_run.sh \
  /home/ckw/venvs/orbbec/bin/python scripts/depth_capture.py \
  --serial CP2C8630023G --out /tmp/calib_p1 --frames 5

# 2) raw pose + truth -> manifest (one call per position)
python3 scripts/top_calib_collect.py \
  --samples evidence/<run>/samples.yaml --id slot \
  --image /tmp/calib_p1/color.png \
  --grid-mm 16 \
  --truth 0.19908 0.00044 --truth-yaw-deg 0.97 \
  --truth-source seated_slot --note "tray seated in the slot"
```

The collector prints the raw pose, the truth and `truth − raw`, and writes
`seed_m` as the raw pose it settled on (so a later re-run scans the same
place). Rules it enforces:

- refuse a duplicate `id` unless `--replace`;
- refuse a manifest whose `frame` differs from the run;
- refuse a failed detection (exit 2) rather than writing a half sample;
- warn when `|truth − raw| > 60 mm` (usually a wrong datum or seed), but still
  record it — a large error may be the thing you are measuring;
- `--print-only` shows the YAML entry without touching the manifest.

Without `--seed` the whole-table search runs; prefer `--seed` (plus
`--grid-mm 16` on the translucent grid tray). The tool always runs raw and
never applies the registered bias, so the fitted offset **replaces** the
current `view_bias` rather than stacking on it.

The manifest is plain YAML and can be edited by hand; keep `seed_m`,
`truth_m` and `truth_source`. A filled-in example:

```yaml
schema: jcheng.perception.top_calib_samples.v1
frame: camera_color_optical_frame
samples:
  - id: slot
    image: evidence/.../top_slot.png
    seed_m: [0.199, 0.001]
    seed_yaw_deg: 1.0
    truth_m: [0.19908, 0.00044]
    truth_yaw_deg: 0.97
    truth_source: seated_slot
    truth_sigma_mm: 1.0
  - id: p350
    image: evidence/.../top_p350.png
    seed_m: [0.348, -0.005]
    seed_yaw_deg: -2.1
    truth_m: [0.375, -0.005]      # from a touch point, NOT from the top camera
    truth_source: touch_point
    truth_sigma_mm: 5.0
```

`seed_m` above is in the raw detector frame; the collector writes exactly the
value it measured.

The seed for a wrist sample comes from the top camera, but the **measurement**
comes from the wrist image, so the two paths stay independent — only the
`cell -> base_link` design translation is shared.

## 4. Run it

```bash
python3 scripts/top_calib_multipoint.py \
    --samples evidence/<run>/samples.yaml \
    --out evidence/<run>/report.json
```

Samples with `role: validation` are excluded from the fit and scored
afterwards. Add `--grid-mm 16 --grid-step-mm 3` when the seeds are rough (the translucent
grid tray needs the dense scan; a single seed only converges within ~2–3 mm).
`--json` prints the full report instead of the table.

The tool **refuses a partial set**: if one image is missing, unreadable, the
wrong resolution, or no edge fit passes the gates, it exits 2 and fits
nothing. A calibration record with a silently dropped point is worse than no
record.

## 5. Truth noise sets the gate

No truth source here is millimetre-perfect: a seated slot is mechanically
constrained (~1 mm), a wrist-chain fit is worth 4–7 mm, and a hand-guided
touch 3–5 mm only near the slot pose (at extended poses it is 20–40 mm and
must not be used — see the 2026-12-04 record). The gate is:

- residual gate `max(3 mm, 2 * truth_sigma_mm)`;
- a richer model must improve the worst fit residual by at least one sigma;
- a **similarity needs at least 5 fit points** (two points always fit a
  similarity exactly, which is not evidence);
- the **validation points must pass the same gate**, or the model is
  rejected;

otherwise the answer is `inconclusive`. Set the sigma honestly:

```bash
python3 scripts/top_calib_multipoint.py --samples ... --truth-sigma-mm 5
```

or per sample (`truth_sigma_mm:` in the manifest, the largest one wins). A
common offset in every truth cancels in the comparison — what matters is the
*spread* of the truth errors, so one consistent datum is fine, a mix of
datums is not.

## 6. Read the report

```
sample          raw x,y          truth x,y        raw err  registered  edge rms  yaw err
p0              0.2056,0.1026    0.2100,0.1000    5.10     22.73       0.89      -0.39
...
model        scale     rot deg    offset (mm)      rms    max   loo
identity       1.0000     0.000   (  0.00,  0.00)    5.07    5.50  5.50
translation    1.0000     0.000   (  4.21, -2.79)    0.52    0.69  1.04
similarity     0.9974    -0.269   (  4.46, -1.29)    0.03    0.04  n/a
```

- `registered` is what the **current** config would produce after its
  `view_bias`; if that column is bad while `raw` is good, the registered
  correction is wrong for these points.
- `loo` (leave-one-out) is the honest number: the worst point predicted by a
  fit that never saw it. In-sample `max` alone can be flattered by a richer
  model.
- The affine model needs ≥ 5 points and is reported for diagnosis only; a
  camera-plane error is projective, and an affine fit mostly overfits.

## 7. Apply the result

- **`translation`** — edit `view_bias.offset_m` in `config/cell_piper_x.yaml`,
  bump `samples:`, update the date/note and the evidence path. Keep the
  measured PnP matrix untouched; the bias is an emission-time correction.
- **`similarity`** — do not hand-edit the matrix. The registry needs a new
  `view_similarity` block (`scale`, `rotation_deg`, `offset_m`) plus the
  emitter change in `shift_target`; that is a schema + code change, not a
  config edit.
- **`inconclusive`** — find the bad truth point first. One wrong truth point
  poisons every model.

## 8. Traps

- Moving the bracket, the camera or the arm base invalidates **all** points;
  re-run the whole set, do not mix old and new.
- Do not use a top-camera target as truth (circular); do not use
  `/joint_states` as pose truth (it is a command cache).
- Truth in `cell` frame means the table plane z = 0, +x forward, +y left.
  A ruler measurement along the table edge needs the same datum as
  `calib_cell_to_base_20261130`.
- `cell_target.py` stays raw on purpose: it is the instrument that shows the
  bias, so it must not be corrected by it.
