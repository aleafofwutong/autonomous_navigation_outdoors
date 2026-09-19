# m1_terrain_strategy_switcher

`m1_terrain_strategy_switcher` 是铜锤 M1 的"地形识别 → WALK / STAIR 自动切换"桥接节点。它订阅 runtime monitor 的 `/terrain/validated_state`，消费上游归一化移动意图，用显式安全状态机在厂商 `WALK` 与 `STAIR` 姿态之间切换。它不接低层关节控制，不实现自主 locomotion，不调用 `Gait/Sand/Climb/PosMove/HighLowStance`。

## 系统架构

```text
/terrain/validated_state (m1_terrain_runtime_interfaces/TerrainMonitorState)
        │  monitor 是安全权威：COBBLESTONE 未标定已被它降级为 UNKNOWN
        ▼
TerrainPolicy（二态 WALK↔STAIR + health/confidence/distance 门）
        ▼
StrategySupervisor FSM ──► /terrain_strategy/state（StrategyState）
        │                        /diagnostics
        ▼
MoveArbiter（唯一 Move 拥有者，20 Hz）──► Genisom HighLevel SDK v0.2.2 ──► M1
```

## 为什么只有 WALK / STAIR

SDK 中 FLAT 有明确对应（`StandUp()` → `MOTION_STATUS_WALK`），STAIR 有明确楼梯姿态（`Stair()` → `MOTION_STATUS_STAIR`）；COBBLESTONE 无 primitive（厂商审计结论 `NO DIRECT PRIMITIVE FOUND`），按 WALK 降速处理。其余姿态（Gait/Sand/Climb 等）没有证据支持自动映射，首版一律不调用。

## 二态策略与 hysteresis

进入 STAIR 必须同时满足（全部持续 `stair_entry.debounce_s=0.5s`）：

1. `validated_terrain == STAIR`；
2. `health_state == HEALTHY`（DEGRADED/LOST 都不算证据）；
3. `raw_confidence >= terrain.min_confidence (0.75)`；
4. `first_edge_distance` 有限、`> 0` 且 `<= stair_entry.trigger_distance_m (1.0m)`。

楼梯在 1.0m 之外时保持 WALK，状态显示 `STAIR_DETECTED_WAITING_DISTANCE`（例如距离 1.43m、触发窗口 1.00m）。这是为了让机器人在实际贴近台阶时才切姿态，避免过早切换后在平地用楼梯步态行走。

退出 STAIR 更保守：只有 `validated == FLAT 或 COBBLESTONE` 持续 `stair_exit.debounce_s=1.5s` 才回到 WALK。退出用 1.5s 而进入只用 0.5s，是因为爬楼途中误退出（切回普通步态）的后果比晚几秒进入严重。

**UNKNOWN 绝不是 WALK**：`validated == UNKNOWN` 或 health 不健康时不构成任何方向的证据——不触发 WALK→STAIR，也不触发 STAIR→WALK，只是保持当前姿态并把 Move 归零。原因：爬楼过程中感知可能短暂漏检（`STAIR, STAIR, UNKNOWN, STAIR`），如果 UNKNOWN 被解释成 WALK，机器人可能在楼梯上切回普通步态。同样地，monitor 因 COBBLESTONE 未标定而输出 UNKNOWN 时，本节点直接 HOLD，不绕过 monitor 的安全逻辑。

## FSM

```text
DISCONNECTED / DISARMED / BLOCKED
ACTIVE_WALK / ACTIVE_STAIR
STOPPING → SETTING_SPEED → REQUESTING_POSTURE
        → WAITING_POSTURE_ACK → WAITING_MOTION_STATUS
FAULT_LATCHED
```

`STOPPING/REQUESTING_POSTURE/...` 与目标是参数化关系（规格建议的 `STOPPING_FOR_STAIR/REQUESTING_STAIR/...` 语义等价，`fsm_state` 字符串加 `status` 字符串共同表达方向）。调试状态序列（`/terrain_strategy/state` 的 `status` 字段）：

```text
STAIR_DETECTED_WAITING_DISTANCE → STAIR_ENTRY_DEBOUNCING → STOPPING_BEFORE_POSTURE_SWITCH
  → POSTURE_SENT_WAITING_ACK → POSTURE_ACK_RECEIVED_WAITING_ROBOT_STATE → ACTIVE_STAIR
STAIR_EXIT_DEBOUNCING → (同样停车/确认序列) → ACTIVE_WALK
```

## WALK ↔ STAIR 切换序列（live 模式）

1. **停车**：MoveArbiter 以 20 Hz 发 `Move(0,0,0)`，等待 `RobotState.speed` 三轴分别低于 `0.05/0.05/0.10`（m/s、m/s、rad/s）且连续 2 个 1 Hz 样本成立，超时 5s 进 `FAULT_LATCHED`；
2. **限速确认**：`speed_level != SLOW` 时发一次 `SetSpeed(1)` 并等 RobotState 确认；
3. **发姿态命令**：worker 线程同步 `Stair(2000)` 或 `StandUp(2000)`；绝不 SDK 回调里调同步 API；
4. **等 ACK**：`OnStair/OnStandUp` 仅表示机器人收到命令，不是完成；ACK 超时 2s 锁存故障；
5. **等状态**：连续 2 帧 `motion_status == STAIR/WALK` 才进入 ACTIVE，超时 8s 锁存。

姿态命令去重：已在目标姿态不重发；in-flight 期间禁止再发；两次姿态命令至少间隔 3s。

## Move 通道

**本节点是 SDK `Move()` 的唯一发送者。** 上游只发布归一化意图：

- `/terrain_strategy/cmd_move_norm`（`geometry_msgs/msg/Twist`）：`linear.x → forward_back`、`linear.y → left_right`、`angular.z → yaw`，全部裁剪到 `[-1,1]`。

> **注意：该 topic 是归一化 SDK 比例命令，不是 SI 速度。Twist 在这里不表示 m/s 或 rad/s。**

Move 比例（`move_scale`）：FLAT 0.60 / COBBLESTONE 0.20 / STAIR 0.15 / UNKNOWN 0.60。UNKNOWN 仍保持当前姿态，0.60 仅避免将 Nav2 的低速命令再次压缩到无法通过进展检查的量级。厂商没有承诺归一化输入与实际 m/s 严格线性，`move_scale` 只是归一化命令缩放，不能解释成目标速度。MoveArbiter 独立 20 Hz 循环执行 watchdog：上游命令超过 0.30s 未更新、terrain 过期（0.50s）、health 不健康、失去控制权、急停、故障、姿态不匹配或切换过程中，期望命令一律归零。厂商最后一条 Move 约维持 1 秒，20 Hz 周期发送可持续覆盖。

## 安全门禁

任何非零 Move 或姿态命令前要求：SDK 已连接、RobotState 新鲜（2.5s）、`control_source == SDK`、`machine_status` 在 allowlist、软/硬急停均 `RECOVER`、无 Fatal/Error 故障锁存、terrain 新鲜且 HEALTHY。任一不满足：Move 归零、不发姿态命令、保持当前姿态（HOLD，不自动 StandUp）。

### machine_status allowlist

默认 `["REMOTE"]`。证据：2026-09-17 在 SDK v0.2.2 × RK3588 v0.3.3 实机上，受控 StandUp 与 13 姿态巡检全部在 `machine_status=REMOTE` 下成功，全程零故障、双急停 RECOVER。`SAFETY` 仍被排除——其触发原因未查清前不得加入。

### 控制权

`auto_take_control=false` 禁止自动抢权；`control_source != SDK` 立即 disarm 并停发非零命令，需人工重新处理。dry-run 下的 `/terrain_strategy/take_control` 只返回"未发送"。

## dry_run 与 arm

默认 `dry_run=true, armed=false`。dry-run 下绝不调用 `Move/SetSpeed/StandUp/Stair/TakeControl/ReleaseControl`；断连时仍以观察者模式发布地形意图（`WOULD_SWITCH_*` / `STAIR_DETECTED_WAITING_DISTANCE`），供离线回放联调。`armed` 每次启动固定为 false，只能经 `/terrain_strategy/arm`（`std_srvs/SetBool`）显式 arm，且 arm 时上述全部安全门必须通过。

## 输出

`/terrain_strategy/state`（`StrategyState`）：raw/validated/stable 地形、置信度、楼梯距离与得分、进入/退出计时、health、FSM、期望姿态、机器人状态、各安全门、Move 比例、姿态命令状态、`last_command/block_reason/status`——足够网页或现场只读显示"当前识别、当前模式、是否等待距离、是否正在切换"。

## 构建与测试（Orin）

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/m1_terrain_calibration_ws/install/setup.bash   # 提供 m1_terrain_runtime_interfaces
colcon build --packages-select m1_terrain_strategy_switcher --symlink-install
colcon test --packages-select m1_terrain_strategy_switcher && colcon test-result --verbose
```

vendor node 只在 Linux aarch64 构建，精确链接 `librobot_sdk.so.0.2.2`（路径由 `GENISOM_ROBOT_SDK_ROOT` 指定，默认 `/home/nvidia/airbot_p6_teleop/third_party/genisom_robot_sdk`）。单元测试使用 FakeSdkAdapter（30 项，覆盖距离门、双向防抖、UNKNOWN HOLD、ACK/状态确认、控制权/急停/故障/过期、dry-run 零调用），不连接机器人。macOS 等非 Orin 环境只构建 portable core/tests。

## 真机启动步骤

**第一阶段（dry-run 联调整链路，机器人不动）**：

```bash
# 终端一：静态 TF（现场外参，见根 README）
# 终端二：ros2 launch m1_terrain_runtime_monitor terrain_with_monitor.launch.py
# 终端三：
ros2 launch m1_terrain_strategy_switcher strategy_switcher.launch.py
ros2 topic echo /terrain_strategy/state
```

人工遥控接近楼梯，确认：STAIR >1m → `STAIR_DETECTED_WAITING_DISTANCE`；≤1m 稳定 0.5s → `WOULD_SWITCH_WALK_TO_STAIR`；离开楼梯稳定 FLAT → `WOULD_SWITCH_STAIR_TO_WALK`。

**第二阶段（live，需用户明确确认现场安全）**：

1. 修改参数 `runtime.dry_run=false` 后重启（启动仍 `armed=false`）；
2. 确认 G20 遥控器 APP 已完全退出、控制权为 SDK；
3. `ros2 service call /terrain_strategy/arm std_srvs/srv/SetBool "{data: true}"`；
4. 持续发布 `/terrain_strategy/cmd_move_norm`（≥4 Hz），机器人开始按地形缩放移动；
5. 任何异常先 `arm=false`，必要时遥控器接管。

## 当前已知限制

- `Stair` 实机切换时延未在运动中验证；首版禁止非零速度姿态切换，强制先停车。
- 厂商普通姿态无任务生命周期；只能组合发送结果、ACK 和 `motion_status`。
- monitor 的 COBBLESTONE 默认降级 UNKNOWN，因此现场鹅卵石段本节点会 HOLD 当前姿态并零速，直到标定完成。
- `MachineStatus=SAFETY` 触发原因未查清；allowlist 只含 REMOTE。
