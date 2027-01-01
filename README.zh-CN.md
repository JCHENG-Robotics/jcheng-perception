# JCHENG Perception

**简体中文** | [English](README.md)

**分布式机器人视觉感知（D 方案）**：树莓派 5 负责图像采集、深度解码、TF 维护、时间戳环形缓存、3D 反投影、目标关联与卡尔曼融合；笔记本 GPU 异步承担两路 YOLO 检测。图像经压缩跨 ROS 2 传输，检测结果携带**采集时间戳**返回；Pi 5 按时间戳回溯匹配深度与 TF，两路观测按距离动态加权，输出统一目标位姿给机械臂规划。

> 状态：**实验性** — v0.2.0 候选（2026-12-03）：代码、离线仿真、单机合成、Pi 5 ARM64
> 合成、腕部真实相机数据链路、腕部总线实测 TF、单姿态桌面平面核验、外机位跨机
> 真实 YOLO 检测链路、ADR 0004 外机位对齐深度、split-edge 入站/融合管线、
> systemd 托管的 split 栈、单次 60 s 双视图 tag run 与离线 ORE 场景 S1 已验证；
> 多姿态精度、可重复的完整双视图、真实矿石精度与运动集成未验证。受支持的
> 主机/GPU/CI 路径为 Jazzy（2026-12-02 起），旧 Pi 5 边缘冻结在其 Humble 厂商
> 容器、不再受 CI 门禁；SAM3 + Qwen advisor 客户端已
> 通过离线测试与两帧实机 HTTP 烟测，但**尚未部署**到管线。
> **固定单元（2026-11-30）**：PiPER X 世界系登记表记录了实测单元基准、TCP、
> 顶视相机外参、腕部内参与腕部手眼；世界系留出集最大误差 8.83 mm，未达到
> 建议的 5 mm 门限，状态为**部分验证**。顶视平面目标求解器与独立的顶视 PnP
> 测量一致到 1.5 mm。域 42 上行中继通过本机双 Context 测试；真实 Pi/笔记本
> 拓扑与 systemd unit **尚未部署**。以上均不新增运动命令。
> **固定单元深度（2026-12-01）**：顶视 Gemini 335L 深度流接入 ROS-free 的
> `depth_target` 核心与 2 Hz `/perception/cell_target` ROS 节点（域 42）。SDK
> 深度单位按与单元一致的 0.8446 倍率缩放；17 mm 标定板检查与棋盘 PnP 相差
> 0.3 mm / 0.5° / 1.1 mm；半透明带盖盒 10 帧重复性为 x/y p95 2.3 mm、高度
> 0.4 mm、yaw 2°。侧壁 RANSAC 将盒子 yaw 标准差降至 0.24°。无种子整桌托盘搜索
> 最差边缘 RMS 0.74 mm；实机节点 20 帧 2.0 Hz、yaw 标准差 0.40°。半透明试剂
> 托盘顶面在深度波段不可测（SDK 返回内部分格栅），该托盘改用彩色已知矩形路径，
> 深度载荷被 MVE 尺寸门限拒绝。坐入托盘的放置槽测量（`slot_target.py`、
> `slot_measurement.v1`）记录槽位 `(0.19905, 0.00248)` m、yaw `0.973°`、框沿
> 4.8 mm；约 45 分钟后空夹具复核在像素级未移动。这是单张坐入图像，部分验证。
> 不新增机械臂运动。
> **双相机伺服（2026-12-02）**：新增顶视 Gemini 335L + 腕部 Gemini 305 的
> 目标生产者（`config/servo_fusion.yaml`、`servo_observation`、
> `scripts/live_fused_target.py`），把顶视彩色与腕部彩色+深度观测融合为供系统
> SERVO 路径使用的 `servo_target.v1`。bring-up 中发现的 mask/ROI、轮廓选择、
> 腕部深度尺度、角点平面与 yaw（模 π、单元平面拟合）缺陷已修复，跨视图门限在
> 两视图相差超过 30 mm / 15° 时拒绝融合。新增恒速位姿跟踪器与
> `--tracker shadow` 旁路文件；跟踪器把有效目标从 61/81 提升到 75/81，控制
> 目标必须以 `source_age_s <= 0.25` 为门限。实机生产者**仅用相机**：一次静止
> 顶视 shadow 运行（25 个目标，5 Hz）与一次 30 s 10 Hz 移动目标 shadow 运行
> （290/294 帧测得，100 ms 预测误差中位 0.015 mm）已记录，但顶视+腕部融合
> 尚未在实机运行（机械臂停在零位时腕部视图被拒绝），且不发布任何运动命令。
> **离线评测（2026-12-02）**：YOLO11n-pose 托盘角点基准（全图与 ROI 裁剪）
> 未达到 P1 退出标准（中位 4.6-5.0 px），亚像素位姿仍由已知矩形边缘拟合给出。
> D18 手眼资格门限与 R5 时钟域/质量登记表为离线增量；单元手眼记录仍为
> **部分验证**，腕部原始深度尺度仍未验证。
> **固定单元腕部与 JCR-MMR-002（2026-12-03）**：审计并修复腕部深度路径两处缺陷（越界
> 角点改为 NaN 而非回绕切片；回退路径对去畸变角点反投影）。托盘深度路径改为在
> 矩形内取 7x7 内缩网格并最小二乘拟合顶面，不再用角点高度门限；没有可用深度
> 平面的视图直接拒绝，不再回退到有偏的单目矩形。三姿态重采集在深度路径生效时
> 仍测得腕部-顶视距离 59-69 mm（大于回退的 52.6 mm），且残差随姿态变化，指向
> j4 58-74° 区间的运动学模型缺口而非平面拟合；运动学包已扩展到 16 个标定板
> 姿态（板内散布 4.31 mm，留一法 4.82 mm），但 P3 双视图 15 mm 门限仍未达到，
> 腕部指标保持**未验证**，顶视主用（top-primary）不变。独立的操作员相机预览
> 服务已退役：生产者成为唯一打开相机的进程，彩色 profile 回退顺序为
> MJPG -> RGB -> YUYV。JCR-MMR-002 瓶身品牌检测器（YOLO-World 两阶段 + DINOv2/HSV）
> 仅作为**配置/参考档案**记录在 ADR 0005 下：Ultralytics YOLO-World 为
> **AGPL-3.0**，检测器保持可选且非默认，仓库不含权重或品牌参考图，内部专用的
> `1015` 数据集不可再分发；任何运行时使用前需要法务签署。不发布任何运动命令。
> **托盘位姿标注与放置工具（2026-12-04/05）**：把操作员点击的顶面标注
>（`tray` 多边形、`tray_center`、两个外侧 `grasp` 中点）转为 YOLO11-pose 数据集
>（`labelme_to_yolo_pose.py`），并提供检测器起草的复核流程与从标注或位姿模型
> 生成抓取目标（`labelme_to_target.py`、`pose_to_target.py --dense`）。39 帧在
> 同一次采集的验证划分上达到 pose mAP50 0.995（中心 1.8 px、夹取 6.5 px、yaw
> 6.9°），但该划分只覆盖一次会话，不能当作跨会话精度。两条实测规则：每个形状
> 必须按自身高度投影（强行放到同一平面会造出 33 mm 偏差）；不能用像素测得的多边形
> 与标称尺寸矩形比较。经典腕部托盘/槽角点检测与边缘拟合
>（`wrist_tray_corners.py`、`refine_corners.py`、`detect_corners.py`）只输出像素，
> 拟合不可信时回退种子。槽位拟合改为以坐入托盘轮廓中心锚定长边，记录目标从
> `(0.19908, 0.00044)` 变为 `(0.19905, 0.00248)` m（yaw `0.973°` 不变）；自由拟合
> 仍窄 10.8 mm，因此这是修正已知偏差，不是精度提升。五点对齐、100 mm 放置门限
>（`slot_zone.py`）与侧视坐入检查（坐好 68 px / 立在框沿 44 与 24 / 空 0）已离线
> 验证；`insert_servo.py` 尚未上实机，1 mm 间隙仍需接触/自定心。Humble Pi 边缘
> CI 已退役，Jazzy 是受支持构建路径。
> 本仓库不包含模型权重，不包含厂商代码，不发布任何运动命令。
> **矿石场景理解（离线 S1，2026-11-26）**：新增 ROS-free 的
> `jcheng_perception_scene` 子模块，提供实例 mask、版本化场景状态、可复现
> CLI 与 mask AP 评测。合成管线已验证；真实矿石精度**未验证**。不新增
> DDS、设备、深度或运动路径。详见 [docs/ORE_SCENE_S1.md](docs/ORE_SCENE_S1.md)。
> 本文为英文主文档的中文对照；如有歧义，以英文版为准。

---

## 离线持稳观测器（2026-12-07）

[离线持稳观测器](evidence/20261206_retention_observer/README.md)使用合成特征窗口和生成的 ArUco 图像验证分类。实物持稳及滑移识别准确率尚未验证。

## 进展（截至 2026-12-17）

离线入座见证报告构建器（[#92](https://github.com/JCHENG-Robotics/jcheng-perception/pull/92)，2026-12-17）新增 `scripts/seat_witness.py` 与 `docs/SEAT_WITNESS.md`。它从观测 JSON 和站点/QA 冻结的容差构建 `jcheng.perception.seat_witness.v1` 记录，输出 `seated`、`edge_only`、`lateral_aligned_not_vertical`、`slipped_after_release` 或 `unknown`；`unknown` 永不计入成功。仓库包含合成的正例、反例与 unknown 夹具及测试。这是草稿、纯离线的构建器：不访问相机、机器人或 DDS，也不作出结果声明。容差、观测位置与标定哈希在站点/QA 签署（E09）之前仍未冻结。ROS 无关测试为 **420 passed、2 skipped**（2026-12-17 本地运行；两项跳过需要 `rclpy`）。

## 进展（截至 2026-12-10）

2026-12-07 文档同步之后没有新的运行时或证据变更，只有文档：`JCR-MMR-002` 身份重命名（[#89](https://github.com/JCHENG-Robotics/jcheng-perception/pull/89)，2026-12-07）重新应用了配置与文档身份，检测器与运行时未变。ROS 无关测试为 **412 passed、2 skipped**（2026-12-10 本地运行；两项跳过需要 `rclpy`）。当 OpenCV 构建提供 `cv2.aruco` 但没有 `detectMarkers` 时，ArUco 持稳测试会条件跳过。持稳/滑移准确率、腕部原始深度尺度、可重复双视角、多姿态精度与运动集成仍为 **未验证**；持稳观测器仍仅限合成数据，缺少带标注的实物手内序列。

## 1. 为什么这样切分

| 约束 | 设计回应 |
|---|---|
| Pi 5 算力有限，YOLO 会阻塞采集/控制 | YOLO 全部在笔记本 GPU；Pi 5 只做毫秒级几何与滤波 |
| 两路相机帧率不同（Aurora 12 Hz RGB / 8 Hz 深度） | 每条消息保留采集时间戳；Pi 5 按时间戳检索深度环和 TF 环 |
| 运动中的腕相机 TF 与图像必须对齐 | 深度帧按其自身时间戳取 TF；采样环内线性 + slerp 插值 |
| 外机位与腕相机精度互补 | 按测量协方差、作用距离、置信度、遮挡做信息加权 |
| 抗遮挡 | 单视图失效时另一视图继续跟踪；轨迹短暂滑行后丢失 |
| 模型迭代不能影响控制链路 | GPU 端热加载、每相机独立模型、异步有界队列、best-effort 状态流 |
| 启动瞬态产生重复轨迹 | 跨相机重复轨迹合并（同标签、距离门限、严格同相机门限） |

## 2. 数据流

```text
        D435i (USB3, 外机位)                 Aurora 930 (腕部, USB2)
               │                                      │
               └──────────────┬───────────────────────┘
                              ▼
                 ┌──────────────────────────────┐
                 │  Pi 5 · jcheng_perception_edge│
                 │  · RGB 采集 / JPEG 压缩        │
                 │  · 深度环 + TF 环（时间戳索引）  │
                 │  · 3D 反投影 / 关联 / 加权融合   │
                 │  · 卡尔曼预测 / 30 Hz 输出       │
                 └───────┬───────────────▲───────┘
       CompressedImage   │               │  Detection2DArray
       + 采集时间戳       ▼               │  + 原采集时间戳
                 ┌──────────────────────────────┐
                 │ 笔记本 GPU · jcheng_perception_gpu│
                 │  · 每相机独立异步队列/线程       │
                 │  · YOLO（Ultralytics/OpenVINO）  │
                 │  · 关键点 / 热加载 / 延迟统计     │
                 └──────────────────────────────┘
                              │
                              ▼
                 /perception/targets  FusedTargetArray
                 → 机械臂抓取规划 / 落点复检
```

**关键契约：GPU 节点绝不改写 `header.stamp`。** 它只把 Pi 5 的采集时间原样带回。时间匹配失败时观测被丢弃，绝不用“最新帧”冒充。

## 3. 相机角色

| 相机 | 角色 | 主要职责 | 典型量程 |
|---|---|---|---|
| 车头 RealSense D435i | `external` | 粗定位、目标搜索、落点复检 | 0.15–2.0 m |
| 腕部 Aurora 930 | `wrist` | 精细抓取关键点、近距离位姿 | 0.10–0.90 m |

任务相位：`SEARCH → COARSE → ACQUIRE → FINE → DROP_RECHECK`。外机位在 `COARSE`/`DROP_RECHECK` 占主导，腕相机在 `FINE` 占主导；相位先验只是相对信息权重，绝对精度仍由距离相关的深度方差决定。

## 4. 仓库结构

```text
jcheng-perception/
├── config/
│   ├── cameras.yaml              # 真实相机/话题/噪声/量程
│   ├── cameras_synthetic.yaml    # 合成演示
│   ├── wrist_tf.yaml             # 腕部总线实测 TF/手眼/伺服映射
│   ├── fusion.yaml               # 关联/滤波/相位先验
│   ├── fusion_demo.yaml
│   ├── frames.yaml               # 外机位静态外参回退
│   ├── cell_piper_x.example.yaml # 固定单元世界系模板
│   ├── cell_piper_x.yaml         # 实测世界系（2026-11-30）
│   ├── gpu.yaml                  # 真实 GPU 模型路径（Ultralytics）
│   ├── gpu_mock.yaml             # 无模型演示
│   ├── gpu_onnx.example.yaml     # ONNX Runtime CPU
│   ├── gpu_openvino.example.yaml # OpenVINO IR CPU
│   ├── gpu_tag.yaml              # AprilTag 参考点模式（定义点）
│   ├── gpu_shadow.example.yaml   # 影子模型模板
│   ├── ore_scene.yaml            # 离线矿石 S1（合成默认）
│   └── ore_scene_public_40_70mm.yaml  # 离线矿石 S1（公开 5 MP 配置）
├── docs/
│   ├── ARCHITECTURE.md           # 节点职责、进程/线程、数据流
│   ├── TOPICS.md                 # 话题/QoS/字段语义
│   ├── TIMESTAMP_AND_TF.md       # 时间戳与 TF 契约
│   ├── FUSION.md                 # 加权公式、相位、滤波
│   ├── DEPLOYMENT.md             # Pi5 + 笔记本部署
│   ├── MODEL_ITERATION.md        # 模型迭代/热加载/调试
│   ├── CALIBRATION.md            # 复用/更新标定
│   ├── CELL_FRAME.md             # 固定单元世界系与标定 SOP
│   ├── templates/                 # 证据包模板
│   ├── FAILURE_MODES.md          # 故障与降级
│   ├── EVIDENCE.md               # 本版本验证记录
│   ├── ORE_SCENE_RESEARCH.md     # 矿石场景调研
│   ├── ORE_SCENE_UNDERSTANDING.md# 架构与模块边界
│   ├── ORE_SCENE_ROADMAP.md      # S0-S8 路线图
│   ├── SCENE_REPRESENTATION.md   # Scene State v1 设计
│   ├── ORE_SCENE_EVALUATION.md   # 评测协议
│   ├── ORE_SCENE_S1.md           # S1 验证报告
│   └── adr/
├── deploy/systemd/               # Pi 宿主机的 split 三进程 systemd unit
├── ros2_ws/src/
│   ├── jcheng_perception_msgs/   # 临时 IDL（M2 提升到 jcheng-interfaces）
│   ├── jcheng_perception_core/   # 纯 Python，无 ROS 依赖
│   ├── jcheng_perception_edge/   # Pi5 节点 + 合成场景 + wrist_tf
│   ├── jcheng_perception_gpu/    # 笔记本 GPU 检测节点
│   ├── jcheng_perception_relay/  # 域 0 上行复制到能力域 42
│   └── jcheng_perception_scene/  # 离线矿石 S1（ROS-free，无权重）
├── scripts/
│   ├── simulate_pipeline.py      # 离线全链路仿真
│   ├── ore_scene.py              # 离线矿石 S1 CLI
│   ├── cell_frame.py             # 世界系校验/组合 CLI
│   ├── run_core_tests.sh
│   └── check_repo.sh
├── tests/                        # 197 项 ROS-free 测试
└── capability.yaml
```

## 5. 快速开始

### 5.1 只跑核心（无需 ROS / 无需硬件）

```bash
python3 -m pytest tests -q
python3 scripts/simulate_pipeline.py
```

仿真包含：移动目标、外机位遮挡窗口、GPU 延迟、TF 插值、双视融合、`DROP_RECHECK`。

### 5.2 构建 ROS 2 包

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash     # 2026-12-02 起的受支持构建路径
colcon build --packages-select \
  jcheng_perception_msgs jcheng_perception_core \
  jcheng_perception_edge jcheng_perception_gpu \
  jcheng_perception_relay \
  jcheng_perception_scene          # 仅离线矿石 S1；纯运行时构建可省略
source install/setup.bash
```

旧 Pi edge（冻结的厂商 Humble 容器）不再受支持：它不受 CI 门禁，也不得作为
部署目标。新的 edge 部署必须先把容器重建到 Jazzy。

### 5.3 单机合成端到端演示（无模型、无 GPU）

```bash
export ROS_DOMAIN_ID=77                # 建议隔离，避免旧 DDS 参与者干扰
ros2 launch jcheng_perception_gpu synthetic_demo.launch.py
```

应看到：`/perception/targets` 中**一条**双视图轨迹，`phase=3`（FINE），权重约 `external 0.2 / wrist 0.8`，`/perception/status` 中 `match_success_rate≈1.0`。

### 5.4 真实部署

```bash
# Pi 5（机器人容器/主机；先 source 厂商工作区以提供
# ros_robot_controller_msgs 和总线服务）
ros2 launch jcheng_perception_edge pi5_edge.launch.py
# 该 launch 默认同时启动 wrist_tf；也可单独启动：
# ros2 launch jcheng_perception_edge wrist_tf.launch.py

# 笔记本 GPU
ros2 launch jcheng_perception_gpu laptop_gpu.launch.py

# 可选：把上行帧从域 0 复制到能力域 42，供 M3 技能链路消费
#（JPEG 字节与采集 stamp 不变）
ros2 run jcheng_perception_relay uplink_relay --config \
  "$(ros2 pkg prefix jcheng_perception_relay)/share/jcheng_perception_relay/config/relay.yaml"
```

中继只是跨域复制；边界、配置与验证见 [RELAY.md](docs/RELAY.md)。目前没有
systemd unit。

生产环境使用 systemd split 栈（`deploy/systemd/`），每个 ingress/fusion/TF 进程
一个 unit，带重启预算与 `OnFailure` 告警；见
[deploy/systemd/README.md](deploy/systemd/README.md)。unit 在 Pi 宿主机上执行
`docker exec` 包装脚本，不新增设备或运动访问。

部署、DDS、相机驱动与单设备所有者冲突见 [DEPLOYMENT.md](docs/DEPLOYMENT.md)。
实机腕部 TF 必须来自 `wrist_tf` 的总线实测关节，不能用厂商 `/joint_states`
命令缓存；缺失 `camera_optical_measured` 时腕部观测会被丢弃。

## 6. 输出契约

| 话题 | 类型 | QoS | 语义 |
|---|---|---|---|
| `/perception/uplink/<cam>/image_compressed` | `sensor_msgs/CompressedImage` | best effort, depth 1 | JPEG；`header.stamp` = 采集时间 |
| 域 42 上的同名上行话题 | `sensor_msgs/CompressedImage` | best effort, depth 1 | `uplink_relay` 从域 0 复制；字节、format、stamp 不变 |
| `/perception/detections/<cam>` | `Detection2DArray` | best effort, depth 10 | 原图坐标框/关键点；stamp 原样回传 |
| `/perception/observations/<cam>` | `TargetObservation` | best effort, depth 10 | 单相机 3D 观测（调试/证据） |
| `/perception/targets` | `FusedTargetArray` | best effort, depth 10 | 融合目标；30 Hz 预测输出 |
| `/perception/status` | `PerceptionStatus` | best effort, depth 5 | 匹配率、延迟、相位、轨迹数 |
| `/perception/gpu_status` | `GpuStatus` | best effort, depth 5 | GPU 队列/推理/模型版本 |
| `~/drop_recheck`, `~/reset` | `std_srvs/Trigger` | service | 强制落点复检 / 清空轨迹 |

完整字段见 [TOPICS.md](docs/TOPICS.md)。

## 7. 已测量的行为（合成场景，2026-11-23）

| 指标 | 实测 |
|---|---|
| 每相机上行/检测/观测 | 10 Hz / 10 Hz / 10 Hz |
| 时间匹配成功率 | 99.0–100% |
| 检测采集→边缘回调延迟 | 27–40 ms（同机、mock 检测器） |
| Edge 单回调耗时 | image 0.4 ms、depth 0.1 ms、detections 0.6 ms、publish 1.3 ms、tf 0.3 ms |
| 输出轨迹 | 1 条 confirmed，双视图融合，权重 0.21 / 0.79，phase FINE |
| 真实模型 CPU 烟测 | ONNX 197.5 ms / OpenVINO 126.7 ms / Ultralytics 1.04 s（首帧），各 4 个框 |
| 真实模型 GPU 烟测 | RTX 3060：Ultralytics 稳态 **9.0 ms（FP32）/ 7.4 ms（FP16）** 单图；ROS 节点平均 54.3 ms/帧 |
| 单元测试 | 197 passed（当前 `main`，2026-11-30） |
| colcon 构建 | 5 包通过（Jazzy 主机） |

> 以上合成指标不是实机精度或延迟验证。真实模型烟测是**单图推理**，不代表
> Pi 5/相机/网络的端到端性能。

> 本机已在独立 venv 安装 **ONNX Runtime 1.32.0**、**OpenVINO 2026.4.1**、
> **PyTorch 2.9.1+cu128 / 2.6.0+cpu、torchvision 0.24.1+cu128 / 0.21.0+cpu、
> Ultralytics 8.4.216**；CUDA 版使用 RTX 3060，`torch.cuda.is_available()=True`。
> ROS 节点通过 venv Python 验证了 ONNX Runtime、Ultralytics CPU 与 CUDA。

### 7.1 Pi 5 与真实相机（数据链路 + TF + 对齐深度 + 双视图）

| 项 | 结果 |
|---|---|
| Pi 5 ARM64 构建 | 4 包通过，27.1 s |
| Pi 5 合成端到端 | 6.2/6.3 Hz、匹配 99.4%、延迟 48 ms、1 条双视图轨迹 |
| 腕部 Aurora | 驱动从本地 SDK 重建；RGB 6.7–6.8 Hz、深度 3.1–6.4 Hz、640×400 |
| 腕部真实链路（mock 蓝色检测） | GPU 4.9 Hz/0 失败；edge 输出 `blue_block-001`，FINE，wrist 权重 1.0 |
| 腕部度量 TF | `wrist_tf` 总线实测 10 Hz、1000+ 次读取 0 失败；`camera_optical_measured` |
| 桌面平面核验 | z=-0.0836 m（参考 -0.0825 m，差 1.1 mm）、倾角 1.21°、RMS 0.61 mm；**单静态姿态** |
| 跨机真实 YOLO（外机位） | 笔记本 RTX 3060 + CycloneDDS；GPU 2.06 fps / 55 ms，edge 收到 16 次检测；时间戳原样回传（运行于较早的分离相机拓扑） |
| 外机位（ADR 0004） | 2026-11-24 已执行：`armpi-ext-cam.service` 停用；`armpi-rs-depth.service` 独占 D435i 并发布彩色 + 对齐深度；配置使用 `/camera/aligned_depth_to_color/image_raw` |
| 对齐深度帧率 | 2026-11-25 重建镜像上彩色 ~6.5 Hz / 对齐深度 ~3.9 Hz（`jcheng-system` 部署验收） |
| Split edge | 每相机独立 ingress + fusion，带 respawn；静态 run 4：外机位 134 + 腕部 226 条连续观测，cross-view 1.55 mm，融合 max/p95/final 2.14 / 1.64 / 1.96 mm；外机位 ingress 看门狗在第 25 s 重启，融合轨迹存活 |
| systemd split 栈 | 每个进程一个 unit（2 ingress + fusion + 腕部/外机位 TF），`Restart=always`、10/300 s 重启预算与 `OnFailure` 告警；2026-11-25 已在机器人安装并观察；22 项静态部署测试 |
| Advisor 客户端 | `sam3_advisor` 后端：`JUDGE` → 一个 `sam3:<prompt>` 框，`SKIP`/`NO_MASK` → 空，传输错误 → `DetectorError`；两帧实机 HTTP 烟测 0.961 / 0.973；**尚未部署**到管线，容量约 0.52 req/s |
| 双视图 tag run 9 | 60 s 内 240 条外机位 + 195 条腕部观测；cross-view 3.37 mm；融合 p95 3.78 mm、final 1.19 mm、max 10.03 mm（26.2 s 处 12.4 mm 视图切换瞬态）；没有 67 mm 参考跳变 |
| 重复性 run 10 | 外机位连续 60 s（267 条观测）；腕部深度读取器在 7.5 s 卡死（26 条观测）；完整双视图窗口**尚不可重复** |
| D435i 深度恢复 | 深度缺失（`uvcvideo -71`）时重启 `armpi-rs-depth`，再 `reset-failed`/启动 ingress；见 [FAILURE_MODES.md](docs/FAILURE_MODES.md) |

> 双视图结果是单次 60 s 运行；run 10 表明腕部深度 DDS reader 仍可能卡死，完整双视图
> 窗口尚不可重复。对齐深度拓扑已部署；多姿态/固定目标精度与运动中的 TF 滞后仍未验证，
> 当前位姿不得直接用于运动。测试未发送运动命令。

### 7.3 固定单元腕部跟进与 JCR-MMR-002 档案（2026-12-03）

| 项 | 结果 |
|---|---|
| 腕部深度审计 | P3 采集的 143 条腕部记录全部使用固定高度单目回退（z 0.017、sigma 0.006），深度门限拒绝了裁剪后的斜视带。修复两处缺陷：`_sample_corner_depth`（越界角点为 NaN，丢弃 65535/0 哨兵）与回退路径的去畸变角点反投影。**P3 门限仍未达到，腕部未验证** |
| 托盘顶面拟合 | 矩形内 7x7 内缩网格，保留托盘高度 30 mm 内样本，最小二乘拟合平面并沿射线投影角点；在 Orin 上启用深度路径（sigma 0.0024、z 0.0124 m）。单靠此项不足以达到 15 mm 双视图门限 |
| 拒绝腕部视图 | 没有可用深度平面的视图抛出 `ServoObservationError` 并报告 “wrist view rejected”，不再融合有偏的单目矩形；接受的腕部观测得分 0.9、零遮挡 |
| 腕部重采集 | 三个命令姿态，采集 B/C。姿态 C 深度路径生效（sigma 0.0022、z 12.2 mm），但腕部-顶视距离为 **59-69 mm**（回退为 52.6 mm），残差方向随姿态变化。**负结果**：深度平面拟合不是主要残差，下一线索是 j4 58-74° 运动学缺口。`evidence/wrist_capture_20261203/` |
| 运动学包 j4 区间 | j4 65-89° 六个姿态加 j4 57-62° 第二板位，合并为 16 个姿态并记录板间对齐；板内散布 4.31 mm（0.62°），留一法最大 4.82 mm（0.92°）；`--board-base` 把拟合锚定为 17 参数。j4 55-56° 仍为外推。`evidence/kinematic_20261203/` |
| 操作员相机预览 | 已退役。感知生产者是唯一打开相机的进程；带 `--preview-jpeg` 时发布 `<top\|wrist>.jpg` 副本，其他工具只读副本。彩色 profile 回退 MJPG -> RGB -> YUYV。每次运行只允许一个生产者，且不要与 CAN 适配器共用 USB 集线器 |
| JCR-MMR-002 瓶身品牌检测器 | **仅文档/配置，非运行时默认。** 两阶段 YOLO-World（开放词表）+ DINOv2/HSV 品牌校验，`imgsz=1280`、`conf/iou 0.2/0.5`；已知弱点包括每品牌仅 2 张参考图、负样本集未充分测试。Ultralytics **AGPL-3.0**；仓库不含权重/参考图；`1015` 数据集内部专用（`consent: not recorded`、`redistribution: none`）；任何运行时使用前需法务签署。`docs/JCR-MMR-002_BOTTLE_BRAND.md`、`docs/adr/0005-promptable-detector-licence-boundary.md`、`config/jcr-mmr-002_bottle_brand.yaml` |

> 2026-12-03 的腕部工作仅用相机，不新增运动命令。伺服仍为顶视主用（顶视权重 1.0 /
> 腕部 0）；在 P3 双视图 <= 15 mm 门限通过前，腕部指标保持**未验证**。

## 8. 设计边界

- **不做运动控制**：不发布 `cmd_vel`、关节、夹爪、串口/CAN 命令；输出是建议位姿。
- **不做安全判定**：规划器/安全层必须自行校验工作空间、限位与目标新鲜度。
- **不在 Pi 5 跑 YOLO**：`jcheng_perception_edge`/`core` 中没有任何检测器导入（有静态测试）。
- **不伪造深度/TF**：时间匹配失败即丢弃；腕相机没有静态外参回退。
- **不信任厂商 `/joint_states` 做腕部几何**：它是命令缓存；`wrist_tf` 用总线
  实测关节 + URDF FK + 手眼发布 `camera_optical_measured`，读不到就不发布。
- **模型权重不入库**：见 [MODEL_ITERATION.md](docs/MODEL_ITERATION.md) 与 [LICENSE-REVIEW.md](LICENSE-REVIEW.md)。
- **运行时不引入 AGPL 检测器**：JCR-MMR-002 YOLO-World 档案可选且非默认，仅作文档/配置；仓库不提交权重或品牌参考图，任何运行时/服务化使用都需法务签署或商业 Ultralytics 许可（ADR 0005）。
- **运行时不消费 `jcheng-interfaces`**：这是显式的 v0.2.0 契约豁免（2026-11-27），
  不是采纳。仓库不导入任何 `jcheng_interfaces` 类型；`jcheng_perception_msgs`
  仍为临时包，待消息提升到契约仓库时再加入 pin。

## 9. 参考与来源

- **机器人结构与标定**：`jcheng-manipulation` v1.0.0
  - TF 树与 `camera_optical_calibrated`：[`docs/hardware/tf_tree.md`](https://github.com/JerichoCheng/jcheng-manipulation/blob/main/docs/hardware/tf_tree.md)
  - 腕相机手眼与光学帧：[`docs/hardware/camera_frames.md`](https://github.com/JerichoCheng/jcheng-manipulation/blob/main/docs/hardware/camera_frames.md)
  - 车头 D435i 内外参（2026-11-20）：`evidence/calibration/20261120/`
- **YOLO 构建参考**：厂商 `ArmPiUltra` 的 `yolov8_detect` / `yolo_detect`
  （Ultralytics + OpenVINO，`ObjectInfo` 发布风格）。本仓库保留“每相机一个模型 +
  Ultralytics/OpenVINO 导出”的做法，但把输出改成带采集时间戳、与 ROS 解耦的
  `Detection2DArray`。
- **`lerobot_piper_local`**：本机副本只包含采集/相机补丁，**没有 YOLO 代码**；
  本仓库借鉴的是其“配置化、先体检、失败早报”的工程习惯，以及相机按序列号/键名
  统一管理的做法。YOLO 部分请以厂商 `yolov8_detect` 为准。

## 10. 文档

- [架构与线程模型](docs/ARCHITECTURE.md)
- [话题与 QoS](docs/TOPICS.md)
- [时间戳与 TF 契约](docs/TIMESTAMP_AND_TF.md)
- [融合与滤波](docs/FUSION.md)
- [部署](docs/DEPLOYMENT.md)
- [模型迭代](docs/MODEL_ITERATION.md)
- [标定](docs/CALIBRATION.md)
- [固定单元世界系](docs/CELL_FRAME.md)
- [深度目标测量（Gemini 335L）](docs/DEPTH_TARGET.md)
- [坐好的托盘位姿测量（放置槽）](docs/SLOT_TARGET.md)
- [双相机伺服目标](docs/SERVO_TARGET.md)
- [故障模式](docs/FAILURE_MODES.md)
- [实机接入记录](docs/HARDWARE_BRINGUP.md)
- [验证证据](docs/EVIDENCE.md)
- [验收报告](ACCEPTANCE.md)
- ADR：[边云切分](docs/adr/0001-edge-gpu-split.md) ·
  [采集时间戳契约](docs/adr/0002-capture-timestamp-contract.md) ·
  [距离加权融合](docs/adr/0003-distance-weighted-fusion.md) ·
  [D435i 单一所有者](docs/adr/0004-camera-device-ownership.md)

## 11. 许可

MIT，见 [LICENSE](LICENSE)。模型权重与第三方推理框架不在其覆盖范围内，
仍按各自的许可证（Ultralytics 默认 AGPL-3.0），由使用者自行遵守，详见
[LICENSE-REVIEW.md](LICENSE-REVIEW.md)。

## 12. 矿石场景理解（离线 S1）

`jcheng_perception_scene` 是 **ROS-free、离线**子模块，提供矿石/岩石实例
分割、版本化场景状态与带 provenance 的评测。它不加入 DDS、不打开设备、不读
深度、不发布运动命令。

```bash
# 确定性合成矿石堆（640x480，36 场景 + 3 空场景）
python3 scripts/ore_scene.py generate-synthetic --out /tmp/ore-data \
  --scenes 36 --empty-scenes 3 --seed 20261127
python3 scripts/ore_scene.py run --dataset /tmp/ore-data --out /tmp/ore-run \
  --config config/ore_scene.yaml
python3 scripts/ore_scene.py selftest --out /tmp/ore-selftest
```

S1 结果（2026-11-26，仅 CPU）：

| 数据 | 范围 | mask AP50 | mask AP50-95 | 计数 MAE |
|---|---|---|---|---|
| 合成，seed 20261127 | 39 场景 / 600 GT | 0.368 | 0.211 | 6.51 |
| 公开 Mendeley `40_70mm`，测试集 | 8 图 / 9,208 GT | 0.043 | 0.012 | 793.5 |

合成结果只验证管线，不证明真实矿石精度。公开结果是一个**域差距 baseline**
（经典方法在密集真实堆上严重欠分割），不是验收结论；本轮不宣称真实矿石精度。

设计与证据：

- [S1 验证报告](docs/ORE_SCENE_S1.md)
- [调研](docs/ORE_SCENE_RESEARCH.md) ·
  [架构](docs/ORE_SCENE_UNDERSTANDING.md) ·
  [路线图](docs/ORE_SCENE_ROADMAP.md) ·
  [场景表达](docs/SCENE_REPRESENTATION.md) ·
  [评测](docs/ORE_SCENE_EVALUATION.md)
- [证据包](evidence/ore_scene_s1_20261126/README.md)
