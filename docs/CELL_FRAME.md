# 固定单元世界系（cell frame）

> 状态：**2026-11-30 实机测量 v0**。`cell→base_link`、`cell→top` 和腕部
> 手眼为 `Partially verified`；TCP 与顶置/腕部链的世界锚点仍有已知缺口
> （见 §7）。未测量条目保持 `Verification: Unverified`。ArmPi 的标定结果
> **不迁移**到本单元。证据：
> [`evidence/calibration_20261130_cell_frame/`](../evidence/calibration_20261130_cell_frame/README.md)。

## 1. 目的与边界

`cell` 是固定工作单元的世界系，也是感知目标、末端位姿、数据集来源和评测
指标的公共参考。它解决的是“同一个点在相机、机械臂和数据集里各说各话”的
问题，不解决：

- 相机内参（运行时在 `config/cameras.yaml` 与驱动 `CameraInfo`；PiPER 单元
  2026-11-30 的内参登记在证据 JSON，尚未接入运行时 `cameras.yaml`）；
- 腕部手眼 `T_ee_cam` 的**静态化**：它是 `flange_link` 上的工具偏置，随姿态
  变化，登记在 `tools[]`，不进 `cell` 变换树；
- 绝对精度（PiPER X 只有 ±0.1 mm 重复精度，没有绝对精度指标）；
- 零位/TCP 误差（会原样进入 `cell` 链）。

本仓库**不重新发布**机器人标定。`cell` 链只是把实测值登记下来，并给出可
复核的残差和证据路径。

## 2. 帧约定

| 帧 | 含义 | 说明 |
|---|---|---|
| `cell` | 单元世界系根 | 原点在**底座前边缘中心**（桌面 z=0）；+X 沿底座朝前，+Y 向左，+Z 向上，右手系，单位 m |
| `base_link` | 左臂（follower）基座 | PiPER X 固定单元里左臂是执行臂；右臂是只读示教臂，**不进入**本变换树 |
| `top_optical` | 顶置相机光学帧 | 以部署时驱动的 `frame_id` 为准；PiPER 单元实测登记为 `camera_color_optical_frame`，示例名不是硬编码 |
| `tcp_left` | 左臂工具中心点 | 夹爪指尖中点；不是法兰面 |

矩阵约定与 `geometry.py` 一致：`p_parent = T_parent_child @ p_child`，行主序
4×4，最后一行 `[0, 0, 0, 1]`。

## 3. 与现有配置的关系

| 文件 | 角色 | 是否被本文件替代 |
|---|---|---|
| `config/frames.yaml` | 运行时外机位静态回退 `T_base_front` | 否；回退值不是单元标定记录 |
| `config/wrist_tf.yaml` | 腕部总线实测 TF + 手眼 | 否；眼在手随姿态变化 |
| `config/cell_piper_x.example.yaml` | `cell` 链模板 | — |
| `config/cell_piper_x.yaml` | 2026-11-30 实测：`cell→base_link`（前边缘 56 mm + 10.58 mm）、`cell→camera_color_optical_frame`（顶置 y=0）、`tools.tcp_left`（150 mm）、`tools.wrist_camera_left`（TSAI 手眼，25.5°）；**2026-12-04** TCP 爪内前向偏置 `f=+7 mm` 与夹爪开口映射（`evidence/calibration_20261204_working_plane/README.md`），顶视 `+27 mm` 已测但**未采用**（`evidence/calibration_20261204_multipoint/README.md`） | — |
| `jcheng-scenarios` environment profile | 声明式 `frames`/`stations`/`zones` | 否；声明不覆盖实测 TF |
| `jcheng-devices` `assets/calibration/` | 设备标定资产（计划布局） | 否；资产策略落地后可迁移 |

`jcheng-scenarios` 的 environment profile 只声明帧名和关系，不写数字；本文件
的 `cell` 链提供数字。两者帧名必须一致，否则消费者会拼错链。

## 4. 标定顺序

1. **夹爪/TCP 几何**：指尖位置、行程、开合方向。2026-11-30 已用卡尺量
   **完整法兰→指尖 150 mm**（53.53 mm 只是手指长度；开口
   25.4–126.53 mm），2026-12-04 又补了真机的爪内前向偏置 `f=+7 mm` 与
   开口映射，见 `tools.tcp_left` 和 5.3。
2. **两相机内参**：`top` 与腕部相机；不需要机械臂运动。
3. **`cell→base_link`**：前边缘基准。2026-11-30 用前边缘到 base_link
   56 mm + 10.58 mm 垫片，并由 4 个手导触点验证（拟合 RMS 4.7 mm、
   留一 max 8.83 mm）。
4. **`cell→top_optical`**：单元里固定标定板，PnP 或 robot-world hand-eye。
   2026-11-30 用板中心在机械臂/相机中心线上的平放棋盘解算，顶置相机
   横向无偏移（y=0，PnP -3.7 mm），4 折留出验证。
5. **腕部手眼 `flange_link→camera`**：眼在手（AX=XB）。2026-11-30 用 j4/j5
   大角度轨迹 + TSAI 解出（板散布 3.12 mm / 0.54°），登记为
   `tools.wrist_camera_left`；轴倾角实测 25.5°，不是名义 30°。
6. **回环验收**：见 §7。

腕部 `T_ee_cam` 是 `tools[]` 里的工具偏置，`cell` 变换树不包含它。

## 5. 测量方法

### 5.1 `cell→base_link`

- 在单元基准上放 3 个以上不共线的标定点（或使用安装孔尺寸图）。
- 用低速度把 TCP 依次触到各点，记录**总线实测关节**（不是
  `/joint_states` 命令缓存）经 URDF FK 得到的 `base_link` 坐标，同时记录
  各点的 `cell` 坐标。
- 输入 JSON（单位必须是米；`holdout` 至少 1 点）：

```json
{
  "unit": "m",
  "points": [
    {"label": "p1", "cell": [0.30, 0.10, 0.05], "base": [0.32, 0.11, 0.06]}
  ],
  "holdout": [
    {"label": "h1", "cell": [0.50, 0.20, 0.10], "base": [0.51, 0.21, 0.11]}
  ]
}
```

- 拟合与生成登记条目：

```bash
# 只看拟合结果（JSON 可解析）
python3 scripts/cell_frame.py --json fit-touch \
  --input evidence/calibration_20261201_cell_frame/touch_points.json

# 生成可粘贴到 config/cell_piper_x.yaml 的 transforms 块
python3 scripts/cell_frame.py fit-touch \
  --input evidence/calibration_20261201_cell_frame/touch_points.json \
  --emit-edge \
  --calibration-id calib_cell_to_base_20261201 \
  --date 2026-12-01 \
  --evidence evidence/calibration_20261201_cell_frame/README.md
```

- 拟合用 Kabsch/SVD；少于 3 点或点共线时拒绝。`--emit-edge` 要求至少 1 个
  留出点，输出 `Partially verified` 的 YAML 边；`Verified` 仍需操作员复核
  证据后才能手工升级。
- `rotation_rms_deg` 在触碰拟合里是**角度代理值**：由点残差和点云半径换算，
  不是直接测量的姿态残差。
- 方法字段：`touch_points`；若来自安装图，用 `vendor_drawing` 并必须另做
  留出验证，不能只写“图纸”。

### 5.2 `cell→top_optical`

- 在单元内固定一块 Charuco/AprilTag 板（不随机械臂移动）。
- 用 `top` 相机多姿态拍板，OpenCV `calibrateCamera`/PnP 解 `T_cam_board`；
  用至少 3 个已知 `cell` 点（板角或基准点）求 `T_cell_cam`。
- 留出至少 2 张图/2 个点做验证，报告重投影残差与留出点误差。
- 方法字段：`pnp_tag`；若同时用机械臂持板解 AX=XB，用
  `robot_world_hand_eye`。
- **工作平面修正：已测、未采用（2026-12-05）**：2026-12-04 测到过
  `b=+27 mm`（一个 pick + 26.93 mm place 残差）并短暂登记为 `view_bias`；
  同日的多点复核发现顶视 x 误差**在桌面上变号**（槽位 +7.7 mm、远象限
  −11.4 mm），常量偏移无法表示，因此**该 bias 已移除**，本边恢复到未经改动
  的实测基线。只有 9 点拟合 + 3 点验证的研究判出平移或相似变换后，才允许
  重新引入修正。证据：
  `evidence/calibration_20261204_multipoint/README.md`；协议：
  `docs/TOP_CALIB_MULTIPOINT.md`。
- **多点复核**：`scripts/top_calib_multipoint.py`（说明见
  `docs/TOP_CALIB_MULTIPOINT.md`）用 **9 个拟合点 + 3 个验证点**比较
  identity / translation / similarity / affine，给 leave-one-out 与
  holdout；门禁是真值噪声感知的，**允许 `inconclusive`**；判出尺度/旋转时
  要加新配置块而不是手改矩阵。
- **边缘高度**：`scripts/top_edge_height.py` 用一个独立真值点解出检测
  实际使用的平面高度（1 mm 高度 ≈ 1–1.8 mm cell x），当前托盘实测
  `h≈0.012 m ± 0.003`（槽位单点，`evidence/calibration_20261204_multipoint/
  edge_height_slot.json`）；改为默认值前仍需已知高度直边的物理复核。

### 5.3 `flange_link→tcp_left`（工具偏置，不是 cell 静态边）

- TCP 挂在会随关节运动动的 `flange_link` 上，**不能**存成
  `base_link→tcp_left` 的静态边；它属于 `tools[]`，不属于 `transforms[]` 的
  cell 树。
- 完整链是 `T_cell_tcp = T_cell_base @ FK(base→flange) @ T_flange_tcp`；FK 由
  URDF/总线实测关节给出。
- 用卡尺/触板测指尖中点相对法兰的平移；夹爪方向用棋盘/直角尺确认。
- 方法字段：`caliper` 或 `touch_points`。
- 本单元的物理夹爪不是 URDF `piper_x_with_gripper` 那款；TCP 以实测为准，
  不用 URDF 夹爪几何推导。2026-11-30 实测完整法兰→指尖 **150 mm**；
  53.53 mm 是手指长度，不是 TCP。
- **“部署”与“实测”分开记**：登记矩阵里的 `y=-7 mm` 是 2026-12-04 的真机
  工作平面偏置（托盘中心在指尖中点前 7 mm，抓取姿态下 = 法兰 −y），
  不是卡尺量出来的物体尺寸。理由、符号与限制见
  `evidence/calibration_20261204_working_plane/README.md`；`T_flange_tcp`
  的旋转仍为单位阵（**倾角未测**）。
- 开口映射不是变换：`jaw.command_to_mm=1000`（命令值单位是 m，0x2A8 反馈
  是 mm）与三个实测点放在 `tools.tcp_left.jaw`；加载器会拒绝与模型差
  > 1 mm 的样本。2026-11-30 卡尺的 25.4–126.53 mm 是机械几何，命令可达
  上限是 profile 的 0.0995 m ≈ 99.2 mm，别把两者混用。

### 5.4 `flange_link→腕部相机`（手眼，工具偏置）

- 眼在手：棋盘固定在单元里，机械臂带着腕相机做**大角度旋转**，解 AX=XB。
- 关键点：TSAI 需要足够的旋转信息量；2026-11-30 第一次 5 姿态（跨度
  ~15°）被 OpenCV 拒绝（`Not enough informative motions`，静默返回单位
  矩阵）。第二次把 j5 俯仰拉到 **28°**、j4 到 16°，TSAI 才收敛。
- 关节角要用适配器的 CAN tick 时钟（`rx_packets` 恒定速率）逐帧插值实测
  值，不能用固定 `sleep` 或命令缓存。
- 验收：固定板映射到同一 `base_link` 位姿的散布 **< 5 mm / 1°**；多方法
  （TSAI/PARK/HORAUD/DANIILIDIS）一致；留一走段稳定。
- 2026-11-30 实测：**3.12 mm max / 1.28 mm RMS**、0.54°、225 帧；
  `T_flange_cam` 登记为 `tools.wrist_camera_left`，轴倾角 **25.5°**
  （名义 30° 未确认）。
- 绝对交叉验证的边界：顶置相机链与腕部链对板的绝对位置差 (28, 11, 41) mm。
  手眼只用相对运动，板位置在 AX=XB 里消掉；差在**世界锚点**——顶置平移靠
  磁带/中心线假设，且板在两个会话之间被移动过；URDF FK 也只在触点那种
  伸展姿态验证到 ~5 mm。折叠姿态下不要把 FK 当厘米级绝对位姿用。
- 方法字段：`hand_eye`。

## 6. 配置字段

`config/cell_piper_x.example.yaml` 是模板，测量后复制为
`config/cell_piper_x.yaml` 再填值。关键字段：

- `cell.basis`：`design_target` / `unmeasured` / `measured`；有 `transforms`
  或 `tools` 时必须是 `measured`。
- `transforms[]`：每条边一个 `parent`、`child`、`matrix`、`method`、
  `calibration_id`、`date`、`evidence`、`verification`、`residual`。
- `tools[]`：工具偏置，字段同上，另加 `name`；`parent` 是动态帧（如
  `flange_link`），**不要求**在 cell 树里。`tools` 不参与 `compose`。
- `method` 枚举：`drawing`、`vendor_drawing`、`touch_points`、`pnp_tag`、
  `robot_world_hand_eye`、`caliper`。
- `verification` 使用统一词汇：`Verified`、`Partially verified`、
  `Unverified`、`Inconclusive`。
- `residual`：`translation_rms_mm`、`rotation_rms_deg`、`held_out_max_mm`、
  `samples`；`Verified` 至少要求 1 个样本，`Partially verified` 也必须有
  residual 块。
- `evidence`：仓库相对路径，不能是绝对路径或含 `..`。
- `cell.invalidation_triggers`：明写什么情况下必须重标。

校验器拒绝：非正交旋转、行列式不为 +1、重复 child、未知 parent、环、
重复 tool 名、缺少 residual 的 `Verified`/`Partially verified`、空证据路径、
`basis` 与 `transforms`/`tools` 不一致。

## 7. 验收标准（建议，待 Board 确认）

以下阈值是**建议值**，不是已测量的承诺；2026-11-30 已做第一次实机测量，
但正式阈值仍待 Board 确认并写入证据：

| 检查 | 建议阈值 |
|---|---|
| `cell→base` 留出点误差 | ≤ 5 mm |
| `cell→top` 留出点误差 | ≤ 5 mm |
| 标定板重投影 RMS | ≤ 2 px |
| 旋转正交性 | 1e-5（校验器强制） |
| 回环 `T @ inv(T)` | ≤ 1e-9（数值） |
| 重复性 | 同一姿态重复 5 次，报告 P50/P95 |

没有留出数据时只能写 `Unverified`，不能写 `Verified`。合成/桌面复算不算
实机验证。

2026-11-30 实测结果（详见证据）：

| 检查 | 实测 | 结论 |
|---|---|---|
| `cell→base` 四点拟合 | RMS 4.7 mm，in-sample max 6.19 mm，留一 max 8.83 mm | 超过 5 mm；`Partially verified`，配置保留前边缘设计平移（该设计平移回放四点为 max 10.6 mm / RMS 7.7 mm） |
| `cell→top` 平面 | RMS 0.293 mm，max 0.582 mm；4 折 max 0.577 mm | 在 5 mm 内 |
| 顶置/腕部重投影 | 0.204 px / 0.117 px | 在 2 px 内 |
| 腕部手眼固定板散布 | 3.12 mm max / 1.28 mm RMS，0.54°，225 帧 | 在 5 mm / 1° 内；`Partially verified`（绝对平移未交叉验证） |
| 手眼方法一致性 | TSAI/PARK/HORAUD/DANIILIDIS ≤ 1 mm；留一走段 ≤ 1 mm | 通过 |
| 腕相机轴倾角 | 25.5°（名义 30°） | 名义值未确认，按实测登记 |
| 腕部链 vs 顶置链绝对板位 | 差 (28, 11, 41) mm | 世界锚点不一致；不据此改手眼，记入已知缺口 |
| 重复性 | 未测 | — |

## 8. 证据与版本

- 证据目录：`evidence/calibration_<YYYYMMDD>_cell_frame/`，内含
  `README.md`、`summary.json`、拟合结果、残差表；模板见
  `docs/templates/cell_frame_evidence/`。首次实测见
  [`evidence/calibration_20261130_cell_frame/`](../evidence/calibration_20261130_cell_frame/README.md)。
  首次实测主机：`ckw@192.168.5.31:22`（Orin；会话期间从
  `192.168.10.101` 迁移，SSH 新主机密钥已确认）。
- 每个标定一个 `calibration_id`；数据集与评测引用它。
- 单元改动（相机支架、夹具、桌面、夹爪）后**必须**新开日期文件，不覆盖旧
  文件；旧数据集保留旧 `calibration_id`。
- 单元改动后若未重标，所有使用 `cell` 链的评测标 `Inconclusive`。

## 9. 硬件会话安全

- 每次实机运动需要单独、明确、当次的操作员授权；不得由 CI、脚本或
  无人值守流程触发。
- 开始前停止 `piper_web`/`piper-capture` tmux，确认网关 inactive；CAN 只允许
  一个写者。
- 低速、小步、单臂；先确认整条实测位姿在 URDF 包络内（R38）。
- 触碰标定点时用软尖/低力矩，避免撞夹具；操作员手边保留软件停止路径。
- 软件停止不是急停；本平台没有 e-stop、抱闸或自碰撞模型。

## 10. 消费者与后续

`cell` 链先服务于离线与评测，按需接入运行时：

- **回放误差**：把回放的 TCP 位姿与示教位姿都变换到 `cell`，按毫米报告。
- **数据集来源**：`provenance.json` 记录 `cell` 的 `calibration_id`。
- **GloVLA 式几何搬运**：`ĉ_j`（物体中心）和 `p_ee` 都在 `cell` 系，
  handoff 球 `r_o=0.12 m`/`r_b=0.18 m` 的门禁才有意义。
- **场景/仿真**：environment profile 的 `frames` 与 `cell` 链同名；Gazebo
  单元按同一原点摆放。
- **静态 PCD（v1，可选）**：只有出现碰撞检查或仿真对齐消费者时才建；固定
  单元没有移动底盘，当前不建，避免资产腐烂。

## 11. 命令

```bash
# 校验模板（允许 incomplete）
python3 scripts/cell_frame.py validate

# 测量后校验并检查证据文件存在
python3 scripts/cell_frame.py --config config/cell_piper_x.yaml \
  validate --check-evidence

# 组合 cell -> 顶置相机光学帧，并映射一个点
python3 scripts/cell_frame.py --config config/cell_piper_x.yaml \
  compose --source cell --target camera_color_optical_frame \
  --point 0.3 0.1 0.0

# 从触碰点拟合 T_cell_base（--json 输出机器可读结果）
python3 scripts/cell_frame.py --json fit-touch \
  --input evidence/calibration_20261201_cell_frame/touch_points.json

# 生成 edges 条目（必须有留出点；输出 Partially verified）
python3 scripts/cell_frame.py fit-touch \
  --input evidence/calibration_20261201_cell_frame/touch_points.json \
  --emit-edge --calibration-id calib_cell_to_base_20261201 \
  --date 2026-12-01 \
  --evidence evidence/calibration_20261201_cell_frame/README.md

# 不读配置的合成自检
python3 scripts/cell_frame.py selftest
```

`compose` 在登记表没有实测边时直接失败；这是刻意的 fail-closed。
