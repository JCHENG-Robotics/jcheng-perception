# Cell frame calibration evidence — template

> **This directory is a template, not evidence.** Copy it to
> `evidence/calibration_<YYYYMMDD>_cell_frame/` and fill every field; delete
> the rows that do not apply and add the raw files. A bundle without
> `touch_points.json`, the fit output and the safety log is not evidence.

## 1. 会话

| 项 | 值 |
|---|---|
| 日期 | `<YYYY-MM-DD>` |
| 操作员 | `<operator>` |
| 授权引用 | `<session authorization record>` |
| 机器人 | `agilex.piper-x` |
| 臂角色 | `follower_left`（左臂执行臂；右臂只读，不参与） |
| 单元 ID | `cell_piper_x_20261129` |
| 标定 ID | `calib_cell_to_base_<YYYYMMDD>` |
| 方法 | `touch_points` |

## 2. 单元基准

- 原点：`<桌面角 / 夹具基准 / 安装孔中心>`
- +X：`<操作员右侧>`
- +Y：`<远离操作员>`
- +Z：`<向上>`
- 草图/照片：`<cell_datum.jpg>`
- 基准点清单（至少 3 个不共线）：

| 点 | cell 坐标 (m) | 说明 |
|---|---|---|
| `p1` | `<x, y, z>` | `<datum corner>` |
| `p2` | `<x, y, z>` | |
| `p3` | `<x, y, z>` | |

## 3. 测量设备与方法

- 触碰工具：`<软尖 / 标定球 / 平板>`
- 关节来源：`<bus-measured joints + URDF FK>`；确认不是 `/joint_states`
  命令缓存。
- TCP 定义：`<指尖中点 / 法兰偏移>`；TCP 测量证据：`<tcp_evidence>`
- 顶置/腕部相机：`<model / serial / optical frame>`（本轮不测量时写
  “not used”）

## 4. 原始数据

| 文件 | 内容 |
|---|---|
| `touch_points.json` | `unit: m`；`points` + 至少 1 个 `holdout` |
| `fit_stdout.txt` | `scripts/cell_frame.py fit-touch` 的完整输出 |
| `cell_datum.jpg` | 单元基准与轴向照片 |
| `<raw log>` | 总线读数、FK 输出或采集日志 |

## 5. 拟合结果

命令：

```bash
python3 scripts/cell_frame.py --json fit-touch \
  --input evidence/calibration_<YYYYMMDD>_cell_frame/touch_points.json
```

粘贴结果：

```text
T_cell_base:
  [...]
fit: <N> points, RMS <x> mm, max <x> mm, angular proxy <x> deg
hold-out: <N> points, RMS <x> mm, max <x> mm
```

- `rotation_rms_deg` 是角度代理值，不是直接姿态测量。
- 留出点误差：`<max mm>`；建议阈值见 `docs/CELL_FRAME.md` §7。

## 6. 验证状态

- `verification`: `Partially verified`（有留出点）/ `Unverified`（无留出点）
- 未覆盖项：`<joint extremes / gripper direction / top camera / repeatability>`
- 重复性：`<same pose x5, P50/P95>`（如做了）
- 结论：`<one sentence, no absolute-accuracy claim>`

## 7. 失效条件

- 顶置相机支架移动、碰撞或重新拧紧；
- 臂基座、桌面、夹具或单元基准改动；
- 夹爪或 TCP 更换；
- 相机/镜头/分辨率变化。

## 8. 安全记录

| 检查 | 结果 |
|---|---|
| 操作员授权 | `<yes/no + ref>` |
| `piper_web`/`piper-capture` 已停止 | `<yes/no>` |
| 网关 inactive | `<yes/no>` |
| 单 CAN 写者 | `<yes/no>` |
| 低速/小步/包络内（R38） | `<yes/no>` |
| 软件停止可用（非急停） | `<yes/no>` |

## 9. 文件清单

- [ ] `README.md`（本文件）
- [ ] `touch_points.json`
- [ ] `fit_stdout.txt`
- [ ] `cell_datum.jpg`
- [ ] `summary.json`（从 `summary.example.json` 复制并填值）
- [ ] `config/cell_piper_x.yaml` 的对应边已更新，且
      `python3 scripts/cell_frame.py --config config/cell_piper_x.yaml \
      validate --check-evidence` 通过
