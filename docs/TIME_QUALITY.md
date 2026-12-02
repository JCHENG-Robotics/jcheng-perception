# 时间质量、时钟域与观察权威

> 状态：实现 + 契约提案。perception 本地实现已可离线测试；`jcheng-interfaces`
> **尚未**增加 C3/C4 字段。本文与 [TIMESTAMP_AND_TF.md](TIMESTAMP_AND_TF.md)
> 配合阅读：前者讲“怎么匹配”，本文讲“这个时间戳值不值得信、能不能用来动作”。

## 1. 为什么需要质量等级

现有流水线已经有 capture-stamp 环和“驱动 stamp=0 用到达时间”的降级，但降级
只写在日志里，没有随样本传播。下游无法区分：

- 机器人本机时钟上的精确采集时间；
- 另一台主机经仿射标定映射过来的采集时间；
- 只有本地到达时间、根本没有采集时间的样本。

“最近帧”不等于“精确帧”；“看到了”也不等于“被允许对这个域动作”。R5 把这两件
事分开：**时间质量随样本走，观察权威与完整性分开表述**。

## 2. 三个时钟域

| 域 | 含义 | 最高质量 |
|---|---|---|
| `robot` | 机器人/edge 的单调时钟，运动与观察的权威时间轴 | `LOCAL_QUALIFIED` |
| `external_affine` | 另一台主机的时钟，经 offset + drift 仿射标定映射到 robot 时间 | `AFFINE_MAPPED` |
| `receipt_only` | 没有采集时钟，只有本地接收时间 | `RECEIPT_ESTIMATED` |

没有“跨主机 PTP 已同步”的假设，也不声称亚毫秒同步。仿射映射只表达“在这段
标定范围内，两钟的差可用一次线性关系近似”，并带残差与漂移上界。

## 3. 四个质量等级

| 质量 | 数值（C4 提案） | 含义 |
|---|---|---|
| `UNKNOWN` | 0 | 时钟身份或关系未知，不得用于动作 |
| `RECEIPT_ESTIMATED` | 1 | 只有接收时间；延迟偏小，采集时刻未知 |
| `AFFINE_MAPPED` | 2 | 采集时间存在，但经过另一时钟域的仿射映射 |
| `LOCAL_QUALIFIED` | 3 | 采集时间直接位于 robot 时钟 |

规则：

- 质量只能由时钟注册决定，**样本不得自我提升**。仿射映射即使残差为 0，也永远
  是 `AFFINE_MAPPED`。
- `qualify()` 只接受有采集时间的时钟；`receipt_only` 必须走
  `qualify_receipt()`，结果最高只能是 `RECEIPT_ESTIMATED`。
- 未知时钟、没有采集时间、超过不确定度/漂移预算的样本一律**拒绝**，不 clamp、
  不静默降级。

## 4. 仿射映射与不确定度

`AffineClockMapping`：

```text
robot_ns = source_ns + offset_ns + round((source_ns - anchor_source_ns) * drift_ppm * 1e-6)
uncertainty = base_uncertainty + residual_ns + ceil(|drift_ppm| * |source_ns - anchor| * 1e-6)
```

- `offset_ns` 是锚点处的 `robot - source`。
- `drift_ppm` 是速率误差，按离锚点的距离累积。
- `residual_ns` 是标定残差上界，不是标准差。
- 总不确定度超过 `max_uncertainty_ns`（默认 20 ms，设计值，不是实测值）即拒绝。
- `|drift_ppm|` 超过 `max_drift_ppm`（默认 1000 ppm）在注册时即拒绝。

实现：[`clock_quality.py`](../ros2_ws/src/jcheng_perception_core/jcheng_perception_core/clock_quality.py)；
测试：[`tests/test_clock_quality.py`](../tests/test_clock_quality.py)。

## 5. C4 媒体引用提案（本地，不立即进 L1）

本地 `MediaReference` 形状：

```text
sensor_id       string
sequence_id     uint64
source_ts_ns    uint64   # 原始源时钟，便于追溯
capture_ts_ns   uint64   # robot 时间；RECEIPT_ESTIMATED 时等于 receipt
receipt_ts_ns   uint64
quality         uint8    # 0..3
uncertainty_ns  uint64
sha256          string   # 64 位小写 hex，可为空
```

若未来提升到 `jcheng-interfaces`，建议作为独立 stream 的新消息，不改变现有
image/detection 话题；旧消费者忽略即可。**触发条件**：出现第二个独立消费者
（例如 learning 的 refill 需要按 observation 精确回放），否则按生态规则留在
perception 本地。

## 6. C3 观察掩码提案（system，不立即进 L1）

建议在 `RobotState` 做增量字段（优先于新消息类型）：

```text
string[] available_chains          # 本帧实际有有效测量的链
string[] required_chains           # 本任务要求完整的链
string[] authorized_action_chains  # 当前租约允许动作的链
bool complete                      # required ⊆ available
```

语义必须写清：

- `complete` 只表示“要求的观察都到了”，**不表示**“允许对这些链动作”。
- `authorized_action_chains` 由租约 scope/chain_id 决定，且必须是
  `available_chains` 的子集；不满足时动作拒绝，而不是把观察标成不完整。
- 兼容：新字段可选，旧消费者缺省视为“全部可用、complete=true、授权不变”。

**决策**：C3 先作为提案；R7 双臂前需要在 system 内做 mock 实现（不先改契约）。

## 7. 明确不做

- 不做跨主机 PTP 承诺，不声称亚毫秒同步。
- 不把 receipt 时间包装成 capture 时间。
- 不因为仿射残差小就把质量提升为 `LOCAL_QUALIFIED`。
- 不在没有第二个消费者时把 C4 提升为跨仓契约。
