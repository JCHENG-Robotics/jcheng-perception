# Depth target ROS node — live on the Orin (2026-12-01)

> **Status: Partially verified (live node, no arm motion).** The rclpy node
> opened the Gemini 335L, measured the top-face target and published
> `std_msgs/String` JSON on `/perception/cell_target` at **2.0 Hz** (20
> frames, domain 42, best effort depth 1). A Python subscriber received the
> full payload. No motion command, no lease and no vendor DDS domain was
> used. The JSON-string transport is temporary; there is no `CellTarget`
> message in `jcheng_perception_msgs` yet.

## 1. Environment

| Item | Value |
|---|---|
| Host | AGX Orin, `ckw@192.168.5.31` |
| ROS | `/opt/ros/jazzy`, rclpy 3.12 |
| Repository | `~/jcheng-perception` (source copy without `.git`/`evidence/`) |
| Python | `~/venvs/orbbec/bin/python` (pyorbbecsdk2 2.0.18, system site packages for rclpy/numpy) |
| Camera | Orbbec Gemini 335L, serial `CP2C8630023G`, depth 640x480 Y16 + colour 640x480 MJPG, `D2C_SW` |
| Node | `scripts/depth_target_node.py`, run via `deploy/orin/run_depth_target.sh` |
| Domain / QoS | `ROS_DOMAIN_ID=42`; `/perception/cell_target` best effort, `KEEP_LAST` 1, volatile |
| Scene | the calibration board (251 x 201 mm) on the table; the arm parked, no motion |
| Camera ownership | the node was the only camera owner; the capture script was not running |

The scene object is the board, not the 128 x 86 mm tray (the tray was not in
the cell during this session). The board is a valid depth target
(`yaw_source=seed`, boundary RMS 44.8 mm) but the MVE's fail-closed gate
would reject it; the node publishes the raw measurement and the gate stays
downstream.

## 2. Node design

`scripts/depth_target_node.py` is a thin `rclpy` wrapper around the ROS-free
`jcheng_perception_core.depth_target`:

- Opens the Gemini 335L with depth + colour, `D2C_SW`, and builds the colour
  intrinsics from `pipeline.get_camera_param()`.
- Loads `config/cell_piper_x.yaml` (`cell -> camera_color_optical_frame`) and
  `config/cell_piper_x_depth.yaml` (`depth_scale` 0.8446, ROI, detector
  parameters).
- Measures on a timer at `--rate-hz` (0.5-5.0, default 2.0) and publishes
  the CLI-shaped payload as `std_msgs/String`.
- `stamp` is the **capture** time (host arrival of the frame, ISO 8601 UTC);
  `processed_at` is recorded separately and `source.processing_ms` carries
  the duration. The device timestamp is kept as
  `source.device_timestamp_us`.
- `--downsample` (1, 2, 4; default 2) subsamples the depth frame and scales
  the pinhole model. The full-res label loop is ~1.1 s on the Orin, below
  1 Hz; 2x keeps the node at 2 Hz with a ~2 mm centre / ~4 mm footprint
  change on the board.
- The node refuses any domain other than 42 and sends no motion command.
  The run script sets `ROS_DOMAIN_ID=42` and sources ROS with `set +u`.

## 3. Live run

### 2x downsample, 2.0 Hz (default)

20 frames, 2026-12-01T09:48Z:

| Metric | Value |
|---|---|
| Published frames | 20 |
| Interval | 0.50 s (2.0 Hz) |
| Processing | 282-376 ms |
| Yaw mean / std | -87.96 / 0.40 deg (`seed`) |
| Footprint | 248.2 x 196.4 mm |
| Payload | `payload_once.json` (1661 bytes, full JSON over DDS) |
| Capture vs processed | `stamp` 09:48:25.941Z, `processed_at` 09:48:26.319Z (378 ms apart) |

One received payload (`payload_once.json`):

| Field | Value |
|---|---|
| `frame_id` | `depth_top_rectangle` |
| `center_m` | `(0.4084, 0.0287, 0.0101)` m |
| `yaw_deg` / `yaw_source` | -88.36 / `seed` |
| `dimensions_m` | 249.0 x 194.9 mm |
| `stamp` / `processed_at` | `09:48:25.941Z` / `09:48:26.319Z` |
| `source.downsample` / `native_resolution` | 2 / 640 x 480 |
| `resolution` | 320 x 240 |
| `source.processing_ms` | 376.5 |

### Full resolution, 0.8-0.9 Hz (for comparison)

10 frames, `node_run_fullres.log`:

| Metric | Value |
|---|---|
| Interval | 1.10-1.35 s (0.74-0.91 Hz) |
| Processing | 1092-1350 ms |
| Yaw mean / std | -87.64 / 0.27 deg (`seed`) |
| Footprint | 250.5 x 200.7 mm |

The 2x downsample costs about 2 mm in centre x and 2-4 mm in the footprint
on this board, while lifting the rate from <1 Hz to 2 Hz. The yaw stays
within 0.5 deg of the full-res mean. The depth target's critical field (the
yaw) is stable; the MVE's `--target-source depth` gate remains the authority
for whether a payload is usable.

## 4. Reproduce

```bash
# on the Orin, camera free:
cd ~/jcheng-perception
bash deploy/orin/run_depth_target.sh --rate-hz 2 --max-frames 20 \
  > /tmp/node.log 2>&1 &

# in another shell (ROS sourced, same domain):
export ROS_DOMAIN_ID=42
python3 evidence/depth_target_node_20261201/subscribe_once.py
```

The `subscribe_once.py` helper uses a best-effort subscriber; the `ros2 topic
echo --once` CLI can exit before the publisher is discovered, so the helper
is more reliable. `ros2 topic hz --qos-reliability best_effort
/perception/cell_target` gives the rate.

## 5. Limits

- **Temporary transport.** `std_msgs/String` JSON, not a typed message. A
  `CellTarget` message in `jcheng_perception_msgs` needs a contract review in
  `jcheng-interfaces`; the JSON fields are the CLI's
  `depth_top_rectangle` shape.
- **Scene.** The board, not the 128 x 86 mm tray. The tray measurement and
  the node target on the tray remain pending the operator placing it.
- **Camera margin.** The full-res pipeline is ~1.1 s/frame; the default 2x
  downsample is a deliberate rate/accuracy trade-off, not a full-res result.
- **No motion.** The node is read-only; it does not command the arm, take a
  lease or join a vendor DDS domain. The arm was parked throughout.
- **Root cause of the depth scale** is unchanged (0.8446 cell-consistent
  multiplier; the SDK/device claim 1.0 mm unit is the outlier).

## 6. Files

| File | Content |
|---|---|
| `node_run_ds2.log` | 20-frame 2x run at 2 Hz (default) |
| `node_run_fullres.log` | 10-frame full-res run at <1 Hz |
| `payload_once.json` | one full payload received over DDS |
| `subscribe_once.py` | best-effort one-shot subscriber used for the capture |
