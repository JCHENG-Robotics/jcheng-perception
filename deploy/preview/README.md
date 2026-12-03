# PiPER cell camera preview service (operator side)

Independent MJPEG preview of the two cell cameras for the Studio PiPER
overview. It is not a runtime node: no arm, no lease, no DDS, no recording. It
owns the cameras when the perception producer does not, and relays the
producer's frames when it does.

Operator-side code: the deployment of record is on the Orin under
`~/Projects/piper-collection/`; this directory is the versioned copy. The
service was deployed on 2026-12-03 with the camera/relay hand-off below.

## Files

| File | Role |
|---|---|
| `camera_preview.py` | the service: Orbbec SDK colour (Gemini) + V4L2 (UVC), MJPEG on `127.0.0.1:8082`, `/api/status`, `/api/stream/{cam}` |
| `camera_preview_supervisor.sh` | keeps the service across camera/relay mode switches (see below) |
| `jcheng-camera-preview.service` | user unit (`systemd --user`), `Restart=always` |

## Install (Orin, user `ckw`)

```bash
# 1. code
cp camera_preview.py camera_preview_supervisor.sh ~/Projects/piper-collection/bin/
chmod +x ~/Projects/piper-collection/bin/camera_preview_supervisor.sh

# 2. token (0600, no `export`; systemd EnvironmentFile format)
install -m 600 /dev/null ~/Projects/piper-collection/config/preview.env
printf 'JCHENG_PREVIEW_TOKEN=%s\n' "$(openssl rand -hex 16)" \
  > ~/Projects/piper-collection/config/preview.env

# 3. unit
cp jcheng-camera-preview.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now jcheng-camera-preview.service
loginctl enable-linger ckw
```

The unit uses literal Orin paths (`/home/ckw/...`); change them only with the
deployment.

## Mode protocol (perception producer coexistence)

The Orbbec SDK keeps a device's UVC handle **for the life of the process**:
`pipeline.stop()` and dropping every reference still leaves another process
with `uvc_open -6 (BUSY)`. A servo run therefore cannot share the camera with
a live SDK pipeline; the two sides hand the camera over at process level.

* The perception producer (`live_fused_target.py --preview-jpeg /dev/shm/jcheng-preview`)
  writes `/dev/shm/jcheng-preview/perception-owner` (its PID) **before its first
  SDK call** and removes it on exit. It also writes the camera's own MJPG
  colour frames to `/dev/shm/jcheng-preview/<top|wrist>.jpg` (atomic,
  best-effort, no re-encode).
* The supervisor runs `camera_preview.py`, which picks a mode at startup:
  * **camera mode** — `perception-owner` absent: open the cameras (SDK/V4L2).
  * **relay-only mode** — request present: no camera access; serve the tap
    files.
  A mode monitor thread exits the process when the request state flips, and
  the supervisor starts the other mode within ~1 s. A stale request (dead PID)
  is removed, so a crashed producer cannot strand the preview.

Verified on the Orin (2026-12-03, camera only): camera mode (both direct) →
producer starts (25 s at 10 Hz) → relay mode with both taps at ~10 fps →
producer exits → camera mode back.

### Ops rules (keep the producer primary)

* **One producer at a time.** Every run that opens a camera must pass
  `--preview-jpeg /dev/shm/jcheng-preview`; a run without it does not ask the
  preview to yield (`uvc_open -6`) and the producer now prints a warning when
  the shared directory exists.
* Keep the preview service running. Stop it (`systemctl --user stop
  jcheng-camera-preview`) only as a fallback if a hand-off fails twice; start
  it again afterwards.
* The camera mode re-checks the request immediately before `pipeline.start`
  and the mode monitor polls every 0.25 s, so a request that lands during an
  open aborts instead of racing.
* **Do not share a USB hub between the cameras and the USB-CAN adapters.**
  The 2026-12-03 sessions showed three `string descriptor ... timed out`
  wedges during arm motion on a shared hub; give the cameras a powered hub or
  direct ports.

## API

`GET /api/status` → `{"ok": true, "cameras": {name: {available, node, format,
backend, width, height, fps, error}}}`; `node` is `orbbec:<serial>`,
`relay:<path>` or a V4L2 node. `GET /api/stream/{cam}` → MJPEG. Token via
`X-Piper-Token`, `Authorization: Bearer` or `?token=`; the service refuses to
listen on a non-loopback address.

The Studio backend (`jcheng-studio/backend/app/adapters/camera_preview.py`)
reaches it through the `jcheng-camera-preview-tunnel` user unit on the laptop
(`127.0.0.1:8082`) and relays `/api/preview/status` + `/api/preview/stream/{cam}`.
