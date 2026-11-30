# 域 42 上行中继（uplink relay）

## 1. 目的

感知栈的相机上行只存在于**域 0**（厂商驱动、edge、GPU 检测同一 DDS 图）。
M3 技能链路的消费端（`jcheng-learning` 推理节点）在**域 42**。`jcheng_perception_relay`
把 `/perception/uplink/<camera_id>/image_compressed` 从域 0 复制到域 42，让域 42
的消费端拿到与检测/融合完全相同的帧。

## 2. 边界

- **只复制** `sensor_msgs/CompressedImage`：JPEG 字节、`header.stamp`、
  `header.frame_id` 原样转发；不解码、不重新编码、不改时间戳。
- 不发布感知状态、融合目标、TF，也不产生任何运动/lease。
- 不改变 edge 的上行限速（`max_uplink_fps`）；中继不会提高帧率，队列满时
  按 best-effort depth 1 丢弃旧帧。
- 一个进程内两个独立 `rclpy` Context：源域和中继域各一个 executor。
  RMW 由**进程环境**决定（`RMW_IMPLEMENTATION`），两个 Context 共用同一实现；
  推荐 CycloneDDS（与域 0 感知栈一致）。域 42 的消费端也应使用 CycloneDDS，
  否则 best-effort 帧可能静默丢失。
- 中继是域 42 相机数据的单点；它退出时消费端只会看到 `observation_age`
  超时并**拒绝出意图**（fail closed），不会复用旧帧。

## 3. 配置

`ros2_ws/src/jcheng_perception_relay/config/relay.yaml`：

```yaml
source_domain_id: 0
sink_domain_id: 42          # 必须为 42（能力平面）
topics:
  - /perception/uplink/d435i_ext/image_compressed
  - /perception/uplink/aurora_wrist/image_compressed
qos_depth: 1
```

`jcheng_perception_core.relay.load_relay_config` 在创建任何 DDS Context 之前
校验：sink 必须等于 42；source ≠ sink；话题必须是绝对路径且不重复；
`qos_depth` 为 1..100。校验失败时进程以退出码 2 结束，不加入任何域。

## 4. 运行

```bash
# 域 0 与域 42 的 DDS 都必须可达（laptop/Orin，和 GPU/学习节点同一主机）
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run jcheng_perception_relay uplink_relay --config \
  "$(ros2 pkg prefix jcheng_perception_relay)/share/jcheng_perception_relay/config/relay.yaml"
```

`--ros-args` 被忽略（`parse_known_args`）；域 ID 只由配置文件决定，不读
`ROS_DOMAIN_ID`。部署为单位文件（systemd）尚未提供，属于 M3 部署项。

## 5. 验证

| 项 | 命令 | 结果 |
|---|---|---|
| 配置解析（ROS-free） | `python3 -m pytest tests/test_relay.py -q` | 7 passed |
| 两 Context 复制（Jazzy） | `python3 -m pytest ros2_ws/src/jcheng_perception_relay/test -q` | 3 passed |
| CI | `ci.yml` → `ros-build-jazzy` 构建 + relay tests | 本 PR 门禁 |

两 Context 测试在源域 91 上发布 `CompressedImage`（stamp 1234.000567890），
断言域 42 收到完全相同的字节、`format` 和 `header.stamp`；另一条测试确认
非 42 sink 在创建 DDS Context 之前就被拒绝。

**证据等级：L1（本机 Jazzy，两个独立域）。** 真实 Pi 5（Humble，域 0）到
laptop/Orin（域 42）的跨机拓扑、CycloneDDS 发现、丢帧率和 systemd 管理均
**Unverified**。

## 6. 与 M3 链路的关系

- 本仓库不发布 `SkillIntent`，也不改变学习节点的相机话题名。学习节点
  `capability.yaml` / `config/inference.yaml` 当前仍是占位名
  `/perception/uplink/top/...`、`/perception/uplink/left_wrist/...`；
  修正为 `d435i_ext` / `aurora_wrist` 是学习仓库的后续 PR。
- 中继只负责"同一帧跨域可见"；观测新鲜度、模型校验和意图拒绝由学习节点与
  系统 `SkillIntake` 各自负责。
