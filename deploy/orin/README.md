# Orin top-camera depth target node

Status: **node implemented; host mock tests pass; live run on the Orin is
recorded in [`evidence/depth_target_node_20261201/`](../../evidence/depth_target_node_20261201/README.md).**
The node publishes an advisory target only; it sends no motion command and
joins no vendor DDS domain.

## What it is

`scripts/depth_target_node.py` is a thin `rclpy` wrapper around the ROS-free
`jcheng_perception_core.depth_target`. It owns the Orbbec Gemini 335L
(`D2C_SW`), measures a table object's top-face rectangle in the cell frame at
1-5 Hz and publishes the same payload the `scripts/depth_target.py` CLI
prints.

| Item | Value |
|---|---|
| Topic | `/perception/cell_target` (`std_msgs/String`, JSON) |
| QoS | best effort, `KEEP_LAST` depth 1, volatile |
| Domain | **42** (`ROS_DOMAIN_ID=42`); the node refuses 0/41/43 and the run script sets it |
| Rate | `--rate-hz` 0.5-5.0, default 2.0; the processing time may limit the effective rate |
| Stamp | the frame's **capture** time (host arrival, ISO 8601 UTC) in `stamp`; `processed_at` is recorded separately and `source.processing_ms` carries the duration |
| Camera | Gemini 335L, serial `CP2C8630023G`, depth 640x480 Y16 + colour 640x480 MJPG, `D2C_SW` |
| Depth scale | `config/cell_piper_x_depth.yaml` `camera.depth_scale` (0.8446) |
| Motion | none; no lease, no `ExecuteMotion`, no CAN |

The JSON-string transport is **temporary**: `jcheng_perception_msgs` has no
`CellTarget` message yet. Adding one is a cross-repo contract change for
`jcheng-interfaces`; until then the JSON keeps the CLI's
`frame_id='depth_top_rectangle'` shape (centre, `cell -> target` transform,
yaw and source, footprint, height, fill, boundary RMS, table/top-plane
diagnostics). A consumer should parse it exactly like the CLI payload.

## Camera ownership

Only one process may own the camera. Do not start the node while
`scripts/depth_capture.py` or another camera process is running; the SDK open
fails closed (`Gemini 335L ... not found` or a pipeline error). Stop the node
before a capture session. The systemd unit is **manual** (not enabled at
boot) for the same reason.

## Install on the Orin

The node needs the perception checkout, the ROS 2 Jazzy environment and the
Orbbec venv. Copy the repository (no `.git`, no `evidence/`) to
`~/jcheng-perception`; the venv is `~/venvs/orbbec` (pyorbbecsdk2, system
site packages for rclpy/numpy).

```bash
# run in the foreground (10 frames, 2 Hz, then exit):
~/jcheng-perception/deploy/orin/run_depth_target.sh --rate-hz 2 --max-frames 10

# production (runs until stopped):
~/jcheng-perception/deploy/orin/run_depth_target.sh
```

The run script sources `/opt/ros/jazzy/setup.bash` with `set +u`, exports
`ROS_DOMAIN_ID=42` and executes the venv python. Override the checkout or
interpreter with `JCHENG_PERCEPTION_ROOT` / `JCHENG_ORBBEC_PYTHON`.

### systemd (manual)

```bash
sudo install -m 0644 deploy/orin/jcheng-depth-target.service \
  /etc/systemd/system/jcheng-depth-target.service
sudo systemctl daemon-reload
# only when the camera is free:
sudo systemctl start jcheng-depth-target
journalctl -u jcheng-depth-target -f
sudo systemctl stop jcheng-depth-target
```

Do not `systemctl enable` it next to a capture unit; the camera owner is
exclusive.

## Verify

```bash
export ROS_DOMAIN_ID=42
set +u; source /opt/ros/jazzy/setup.bash; set -u
ros2 topic list | grep cell_target
ros2 topic echo --qos-reliability best_effort /perception/cell_target --once
ros2 topic hz --qos-reliability best_effort /perception/cell_target
```

The node log prints one line per publish with the centre, yaw, yaw source,
footprint, capture time and processing time.
