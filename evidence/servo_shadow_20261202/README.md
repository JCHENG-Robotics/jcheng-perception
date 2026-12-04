# 2026-12-02 — camera-only tracker shadow run (Orin)

Status: **hardware session, camera-only, no arm motion**. This is the first
real-sensor run of the shadow path. It validates plumbing and static-noise
behaviour; it does **not** validate moving-target prediction.

## Setup

* Orin (`ckw@192.168.5.31`), Orbbec venv `~/venvs/orbbec`, source synced to
  `~/shadow-20261202-perception` at the merged `e63f68d` tree.
* Joint state read from the running gateway (`127.0.0.1:8768`, read-only
  `/v1/state`, token taken from the gateway process env into a 0600 file).
* Cameras: Gemini 335L (top, `CP2C8630023G`) and Gemini 305 (wrist,
  `CV2F861000LH`); both enumerated.
* Command:

```
cd ~/shadow-20261202-perception
~/venvs/orbbec/bin/python scripts/live_fused_target.py \
  --gateway http://127.0.0.1:8768 --token-file /tmp/shadow_gateway.token \
  --out /tmp/shadow_servo_target.json \
  --tracker shadow --tracker-log /tmp/shadow_tracker.jsonl \
  --allow-single-view --view top \
  --duration-s 10 --frames 25 --rate-hz 5
```

## Why top-only

The arm is parked at its zero pose (`joint1..6` within ±0.11 rad), so the
wrist camera is not over the cell: every wrist observation was rejected with
a 1.9-2.9 m footprint. Moving the arm is a separate motion authorization and
was **not** requested or performed. `--allow-single-view --view top` keeps
the top measurement; the fused target is top-only (`weights: top_335l 1.0`).

## Result (25 targets, 5 Hz, 200 ms interval)

| field | median | p95 | max |
|---|---|---|---|
| shadow prediction error | 0.0010 mm | 0.0026 mm | 0.0062 mm |
| estimated speed | 6.7 mm/s | 15.0 mm/s | 21.0 mm/s |
| position x | 0.2161 m | 0.2167 m | 0.2169 m |
| position y | 0.1165 m | 0.1179 m | 0.1189 m |
| yaw | -0.16 deg | 0.37 deg | 0.55 deg |

* 25/25 targets measured, 25/25 valid, 0 coasted.
* `source_age_s` is 0 at every record (a measurement every frame);
  `predicted_source_age_s` is the 0.200 s sample interval.
* The tray is static, so the shadow prediction error is effectively zero
  (1-6 um). The **speed estimate is noise**: 6.7 mm/s median, 21 mm/s max,
  which sits at/above the 0.015 m/s hold gate. That is the evidence for the
  speed gate: without it the filter would extrapolate measurement jitter.

## Moving-target follow-up (10 Hz)

A second camera-only run (30 s, 10 Hz, top-only) caught a person hand-moving
the tray: speed 69.6 mm/s median / 144 p95 / 236 max. The shadow prediction
error at 100 ms was 0.015 mm median / 0.031 p95 / 0.064 max; a zero-order
hold at the same speed would be ~7 mm. 290/294 frames measured, 4 coasted and
bridged, all valid. See `moving_10hz/`. It is moving-target consistency data,
not an independent pose-accuracy run (the reference is the next measurement,
and no in-motion frame was saved).

## Fused top+wrist follow-up (10 Hz)

After the arm was hand-guided to a working pose (teach, then exit and reset;
no commanded motion), a 10 s fused run at 10 Hz produced 40 measured targets
with `top_335l 0.30 / wrist_305 0.70`. The settled fused pose was
(0.2125, 0.1207 m) / -0.92 deg and the shadow prediction error was 3.6 um
median / 52 um max at 100 ms; 11 frames were fusion-rejected and coasted, and
the first 3 measured frames locked onto another bright object before the
wrist prior settled. See `fused_10hz/`.

## Limits

* Static tray only; no moving-target run was possible without an operator
  moving the tray by hand (not part of this session).
* Top-only: no fused wrist view, so the fused top+wrist shadow path is still
  unexercised on hardware.
* One 25-frame run at 5 Hz; latency figures are the laptop bench, not this
  session.
* No arm motion, no `ExecuteMotion`, no lease. The published target file was
  written but never read by a motion client.
