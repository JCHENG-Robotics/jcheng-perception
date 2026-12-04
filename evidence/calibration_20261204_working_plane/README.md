# Working-plane corrections folded into the cell registry — 2026-12-04

Two constant terms measured on the real PiPER X cell during the
2026-12-04 pick/place session, plus the gripper opening mapping observed in
the same session. They are folded into `config/cell_piper_x.yaml` so the
operator no longer hand-adds them per run:

| term | value | applied to | state |
|---|---|---|---|
| `b` top-camera cell-x bias | **+27 mm** | `view_bias` on `cell -> camera_color_optical_frame` (emitted target) | Partially verified, 1 working point |
| `f` TCP -> in-jaw tray centre | **+7 mm** along cell +x | `tools.tcp_left`, translation y (see frame note) | Unverified, derived |
| jaw opening mapping | `gap_mm ~= 1000 x command` | `tools.tcp_left.jaw` | feedback-verified |
| jaw tilt | **not measured** | rotation stays identity | Unverified |

Session record: `servo_session/calib_retrain_20261204/README.md` sections
20.10-20.16 (operator-side workspace, not git). This file is the repository
record the config cites.

## 1. What was observed

All positions are in the `cell` frame (table z = 0, +x forward, +y left).

### 1.1 Pick (2026-12-04 18:0x-18:3x)

The top camera (`YOLO11n-seg` seed + dense known-rectangle fit,
`servo_session/find_tray_top.py`) reported the tray at
`(0.3483, -0.0045) m, yaw -2.10 deg`. A pick planned at that pose missed:
the operator saw the jaws **right (cell -y) and behind (cell -x)**, and two
successive `+X 0.010` corrections were needed. The accepted target was
`(0.3683, 0.0025) m`, i.e. `+0.020 m` in x over the detected value, with
close travel 55.4 mm and the 3 mm grasp-probe following (grasp accepted).

The pick centres the jaws on the tray, so the tray's true cell x equals the
TCP x that worked:

```text
tray_true = detected + 0.020
```

### 1.2 Place (2026-12-04 18:4x)

The first place carried the pick correction over to the slot:

```text
TCP_target = slot + 0.020,  slot = (0.199, 0.0004)   (wrist-derived, not top camera)
```

The operator measured the released tray **26.93 mm too far forward (+x)**.
With the tray held rigidly, the landing is the TCP plus the in-jaw offset
`f`:

```text
0.020 + f = 0.02693  ->  f = 0.00693 m ~= 7 mm
```

The replay used `place_x = 0.199 - 0.007 = 0.192` (y unchanged) with
`--soft-seat`; the tray landed in the black slot and the operator's re-check
put it 2 mm short of centred. That closes the loop:

```text
pick:  b - f = 0.020        (jaws centred on the detected tray)
place: b is irrelevant      (the slot value is wrist-derived truth)
     -> b = 0.02693 m ~= 27 mm,  f = 0.00693 m ~= 7 mm
```

`b` is the part of the top-camera x that the projection under-reports; the
detected pose becomes the true pose after `+0.027 m`.

### 1.3 Opening mapping

`GRIPPER position_rad` carries **metres** in the deployed profile
(`configs/robots/piper_x/profile.yaml`, `gripper.unit: m`), and the 0x2A8
feedback is millimetres:

| command | feedback |
|---|---|
| 0.0626 | 62.4 mm |
| 0.075 | 74.7 mm |
| 0.0995 | 99.2 mm (99.3 mm on a later open) |

Least squares: `gap_mm = 997.3 x command - 0.0 mm`, i.e. **`gap_mm ~= 1000 x
command`** to within 0.8 mm over the tested range. The practical reading: a
command of 0.075 is a **75 mm** gap, not the 101 mm that the 2026-11-30
caliper note suggests; that is why a 0.075 opening pressed an 86 mm tray
(section 20.11) and 0.0995 did not (section 20.12).

`0.11` is rejected by the gripper profile (`upper: 0.0995`); `0.0995` is the
usable maximum.

## 2. How it is written into the registry

- **Top camera**: the measured PnP matrix is left exactly as measured. The
  correction is a new `view_bias` block on the
  `cell -> camera_color_optical_frame` edge
  (`offset_m: [0.027, 0, 0]`, `sigma_m: [0.010, 0.010, 0.010]`, one sample,
  `Partially verified`) and is added to the raw back-projected cell position
  when a target is emitted, the same convention as `config/view_bias.yaml`.
  Rationale: the bias is an observation-model correction, not a claim that
  the camera sits 27 mm elsewhere. The detector's own output therefore stays
  reproducible from the measured matrix and from the committed evidence, and
  the correction carries its own date/samples/evidence. It is a translation
  in the cell frame, so it is constant for every homography height (the
  0.017 m tray plane and deeper targets move together).
  Applied by `scripts/box_target.py`, `scripts/depth_target.py` and
  `scripts/depth_target_node.py`. `scripts/cell_target.py` (board
  measurement / calibration monitoring) deliberately stays raw: it is the
  instrument that shows the bias, so correcting it there would hide it.
- **Tool**: `T_flange_tcp` translation becomes `(0, -0.007, 0.150)`. The
  grasp orientation in `grasp_mve.py` maps flange +y to cell -x, so cell
  `+x 7 mm` is flange `-y 7 mm`. With `f` in the tool, commanding the TCP
  point at a detected tray centre / slot centre puts the **tray centre**
  there, which is why `+0.020` and `-0.007` disappear from the call sites.
- **Jaw block**: `tools.tcp_left.jaw` records the closing axis, the
  command-to-mm factor and the three measured points. `jaw.tilt_deg` is
  `null`.

## 3. Limitations (read before trusting a number)

1. **`b` has one working point.** It was verified at x ~ 0.348 m. The
   x ~ 0.21 m position was never checked against an independent top-camera
   truth: the 16:0x place check (section 20.2, `dx` -0.3/+3.0 mm) used a
   target that came from the same top camera, so it is circular and neither
   confirms nor refutes a constant `b`. If a later pick near the slot is off
   by a different amount, `b` is a scale/pose error, not a constant, and this
   correction must be re-fitted with a second independent truth point.
2. **The b/f split is underdetermined in general.** It is unique only under
   the assumption that `b` is a constant cell-x bias and `f` a constant
   TCP-to-in-jaw-centre offset. Both were measured at the same grasp pose
   (`--grasp-z 0.012`, wide opening 0.0995); a different grasp depth can move
   `f` (close travel is non-monotonic in grasp height, section 20.3/20.7).
3. **cell y is not corrected here.** The pick also needed `+Y 0.007`
   (operator saw the jaws 7 mm right). That term is left out because it is
   not separable from the detector's y bias and the place y residual
   (-22.3 mm, reproducible to 0.11 mm) points at release slip rather than a
   rigid offset. A pick still needs `+Y 0.007` by hand until it is resolved.
4. **Tilt is not measured.** This session only showed that the
   grasp-high press was caused by the narrow opening, not by tilt
   (sections 20.11-20.12). `T_flange_tcp` rotation stays identity; a real
   tilt changes the sign of `f` with the grasp pose and must be measured
   before this offset can be called a tool property.
5. **Close travel is not a gap and not a quality signal.** Accepted runs read
   55.3-55.9 mm, rejected ones 54.1-52.0 mm, and the value depends on where
   the fingers land on the tray wall. Do not convert it to millimetres
   through the jaw mapping.
6. The `0.0995` ceiling is a profile limit, not a mechanical limit; the
   caliper stroke (101.13 mm) is not reachable through this command path.

## 4. Reproduce / re-check

```bash
# top camera: the measured matrix and the registered bias are separate
python3 - <<'PY'
import yaml
cfg = yaml.safe_load(open('config/cell_piper_x.yaml'))
edge = [e for e in cfg['transforms']
        if e['child'] == 'camera_color_optical_frame'][0]
print(edge['matrix'][0][3])        # 0.609461515535, the measured PnP value
print(edge['view_bias']['offset_m'])  # [0.027, 0.0, 0.0]
PY

# the CLI adds the bias once (the detector output is raw)
python3 scripts/box_target.py --image <top image> --expected 0.2094 0.1288 1.48 --json \
  | tee /tmp/target.json   # center_m includes view_bias_m

python3 -m pytest -q tests/test_cell_evidence.py tests/test_cell_frame.py \
  tests/test_known_rectangle.py tests/test_depth_target.py
```

To re-verify `b` on the real robot, take one top-camera tray detection and
one independent truth position of the same tray (a wrist-view measurement or
a touch point), then compare the two x values at a **different** working
point than x ~ 0.35 m.
