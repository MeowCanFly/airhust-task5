# mission_control 零基础答辩与代码讲解手册

> 适用生产代码基线：`ef1e4fb`
>
> 对应最终整机候选：`b8afaae`。二者生产代码一致，`ef1e4fb` 相对候选只增加验收/交接文档。
>
> 本文目标：即使读者此前不知道 ROS 和状态机，也能沿着数据流讲清集成代码、演示关键路径并回答常见追问。

## 1. 先用一句话理解本包

`mission_control` 是任务决策层：

> 它接收“我飞到哪里了、飞控是否正常、前面有什么、视觉看到了什么”，决定“现在处于哪个任务阶段、目标点去哪里、何时请求 OFFBOARD/解锁/降落”，但**绝不直接发布底层 setpoint**。

本包只做两件对外的事：

1. 发布 `/mission/goal` 和 `/mission/state`；
2. 调用 `/mavros/set_mode`、`/mavros/cmd/arming`、`/mavros/cmd/land` 三个 Service。

真正连续控制飞机的是 `planning_avoidance`。它读取任务目标和障碍，成为 `/mavros/setpoint_raw/local` 的唯一生产发布者。

## 2. 两层代码为什么要分开

本包最重要的设计是把“决定”与“通信”分开。

```text
mission_node.py
  收消息、转 dataclass、发布 topic、调用 Service
               │
               v
mission_state_machine.py
  纯 Python 状态机，不 import rospy
  决定保持、换目标、迁移或安全终止
```

### `mission_state_machine.py` 做什么

- 保存最新位姿、飞控状态、障碍、门环和识别结果；
- 检查消息是否新鲜、frame 是否正确、状态是否安全；
- 决定当前状态的目标点；
- 在所有正常切换中统一更新状态；
- 生成 `Goal` 和 `ServiceRequest` 给 ROS 适配层。

它不依赖 ROS，所以可以直接在 Windows 或没有 Gazebo 的机器运行纯逻辑测试。

### `mission_node.py` 做什么

- 从 ROS 参数读取 `MissionConfig`；
- 把 ROS 消息转换成状态机 dataclass；
- 约 20 Hz 调用 `machine.update(now)`；
- 状态变化时发布 `/mission/state`，约 1 Hz 重复；
- 目标变化时发布 `/mission/goal`；
- 取出状态机产生的 ServiceRequest，调用 MAVROS。

它不自己决定“下一步应该穿门还是搜索”，避免业务逻辑藏在消息回调里。

**答辩短句：** 纯逻辑层解决“任务该怎么走”，ROS 适配层解决“ROS 消息怎么进出”。

## 3. ROS 最小背景

### Topic

Topic 是广播频道。比如视觉节点不知道谁会消费门目标，只向 `/vision/passage_targets` 发布；`mission_control` 订阅这个频道。

### Callback

消息到时自动进入 `pose_cb()`、`passage_cb()` 等函数。回调不加锁地分析全局任务，只把输入放进状态机，避免多个线程同时决定状态。

### `header.stamp`

消息自带的数据产生时间。防止“网络晚了，旧障碍刚刚才到”也被当成新鲜障碍。

### Parameter

配置项，例如 `~pose_timeout=0.5`、`~gate1_observe_x=8.05`。启动时由 `bringup.launch` 覆盖节点默认值。

### Latch

`/mission/goal` 和 `/mission/state` 使用 `latch=true`。新订阅者能收到最后一条，但状态机仍检查消息时效。

### Service

Service 是“请求—响应”。OFFBOARD、arming、land 不是持续数据流，因此用 Service，不用 Topic。

## 4. 代码文件地图

| 文件 | 作用 | 第一次阅读重点 |
| --- | --- | --- |
| `scripts/mission_state_machine.py` | 全部任务决策 | `States`、`MissionConfig`、`MissionStateMachine.update()` |
| `scripts/mission_node.py` | ROS 适配器 | 回调、`run()`、`call_service()` |
| `launch/bringup.launch` | 启动完整链路并配置参数 | 调用了哪些包、覆盖了哪些值 |
| `test/test_state_machine.py` | 纯逻辑、ROS 边界、mock 契约 | 测试名对应哪条安全规则 |
| `test/test_evaluation_contract.py` | 启动和仓库资产契约 | 完整链路是否真的接入 |
| `docs/validation.md` | 按时间累积的验证记录 | 文件末尾的最终三 seed/seed2 |
| `docs/state-machine-guide.md` | 快速阅读入口 | 正常与异常主线速查 |

## 5. 不要从 1500 行代码开头读

按下面顺序阅读：

1. `States`：确认 16 个公开状态。
2. `MissionConfig`：理解超时、容差、距离和门搜索参数。
3. `MissionStateMachine.update()`：每次 tick 的唯一入口。
4. `_begin_tick()`、`_check_global_failures()`、`_flight_precheck()`：先看公共安全。
5. 各状态 handler：每个状态只找“等待、目标、出口、失败”。
6. `_transition()`：所有状态变化统一从这里发生。
7. `MissionNode.run()`：最后看状态机输出如何进入 ROS。

不要一上来背 dataclass 或 40 多个参数。它们是输入、输出和配置容器。

## 6. 数据结构代表什么

### 输入事实

| 类型 | 从哪来 | 关键字段 |
| --- | --- | --- |
| `PoseSample` | `/mavros/local_position/pose` | `stamp, frame_id, x, y, z` |
| `FlightStateSample` | `/mavros/state` | 是否连接、是否解锁、模式 |
| `SetpointSample` | `/mavros/setpoint_raw/target_local` | 避障 setpoint 是否仍存活 |
| `ObstacleBatch` | `/pointcloud/obstacles` | `valid`、时间戳 |
| `PassageBatch` | `/vision/passage_targets` | 门/环 kind、index、visible、中心 |
| `RecognitionBatch` | `/vision/recognitions` | QR/PAD 标签、类别、map 位置 |

### 输出事实

| 类型 | 含义 |
| --- | --- |
| `Goal` | `map` 系目标点，不是 setpoint |
| `ServiceRequest` | 请求适配层调用 MAVROS Service |

### 为什么 `PoseSample` 同时有 `stamp` 和 `received`

- 位姿的 `stamp` 用来判断 map 数据是否新旧；
- 飞控 State 没有可靠的业务数据 stamp，所以用本进程收到它的 `received` 时间判断连接流是否还活着；
- setpoint 同时检查它的 stamp 和 received，避免旧回填或流停更。

## 7. 一次 `update()` 到底发生什么

`MissionStateMachine.update(now)` 是状态机的唯一入口。

```text
update(now)
  |
  +-> _begin_tick(now)
  |     检查 ROS 时间是否合法/回退
  |     接收本 tick 前到达的输入
  |
  +-> _take_pending_recognitions()
  |     每批图像识别只消费一次，重复回放不能多算周期
  |
  +-> _check_global_failures(now)
  |     Service 连续失败、map 位置跳变
  |
  +-> INIT/SAFE_HOLD/ABORT/DONE 专用分支
  |
  +-> _flight_precheck(now)
  |     FCU、map pose、setpoint、解锁、OFFBOARD
  |
  +-> _dispatch_active_state(...)
        调用当前状态对应的 _update_xxx()
```

每个 handler 最终只做三类动作：

1. 保持当前状态；
2. `_set_goal()` 换目标；
3. `_transition()` 换状态。

**读懂一个 handler 只需问：它在等什么？现在目标是什么？什么条件离开？失败去哪里？**

## 8. `mission_node.py` 的运行闭环

### 初始化

`MissionNode.__init__()` 完成：

1. 用 `MissionConfig` 字段名读取 ROS 私参；
2. 创建状态机；
3. 只创建两个 Publisher：goal、state，均 latch；
4. 创建三个 MAVROS ServiceProxy；
5. 订阅六个输入 Topic。

`RosBoundaryTest.test_production_publishers_and_forbidden_interfaces` 会检查生产节点没有多发布 setpoint，也没有订阅 Gazebo 真值或 `/mission/qr_text`。

### 回调

每个回调只做消息到 dataclass 的转换，再在 `RLock` 下调用 `add_*()`。

例如位姿回调：

```text
ROS PoseStamped
  -> 读 header.stamp/frame_id/position
  -> PoseSample
  -> machine.add_pose()
```

### 主循环

`MissionNode.run()` 约 20 Hz 执行：

1. 尝试读取本轮首门布局；
2. 在锁内调用 `machine.update(now)`；
3. 读取状态、goal、ServiceRequest 和日志；
4. 状态变化或 1 秒到期时发布 `/mission/state`；
5. goal 版本变化时发布 `/mission/goal`；
6. 调用 ServiceRequest；
7. `rate.sleep()`。

20 Hz 是任务决策频率，不是底层 setpoint 频率。

## 9. 16 个状态与主状态序列

`States` 中的合法状态固定为：

```text
INIT, TAKEOFF, HOVER_3S, CROSS_OBSTACLES,
GATE_ALIGN, GATE_CROSS, RING_ALIGN, RING_CROSS,
RETURN_CORRIDOR, QR_INSPECT, PAD_SEARCH,
PAD_APPROACH, LAND, DONE, SAFE_HOLD, ABORT
```

默认 gate 主线：

```text
INIT
 -> TAKEOFF
 -> HOVER_3S
 -> CROSS_OBSTACLES
 -> GATE_ALIGN
 -> GATE_CROSS
 -> GATE_ALIGN
 -> GATE_CROSS
 -> QR_INSPECT
 -> PAD_SEARCH
 -> PAD_APPROACH
 -> LAND
 -> DONE
```

### 状态职责表

| 状态 | 正在等什么 | 当前目标 | 正常出口 | 失败出口 |
| --- | --- | --- | --- | --- |
| `INIT` | FCU 连接、map 位姿、连续 1 s setpoint、OFFBOARD 确认 | 尚无飞行目标 | `TAKEOFF` | 超时 `ABORT` |
| `TAKEOFF` | 解锁确认、到达起飞高度 | `(0,0,1.2)` | `HOVER_3S` | 解锁超时 `ABORT` |
| `HOVER_3S` | 在 XY 0.25 m、Z 0.15 m 容差内累计 3 s | `(0,0,1.2)` | `CROSS_OBSTACLES` | 公共安全失败 |
| `CROSS_OBSTACLES` | 障碍输入新鲜 valid；先在 x=0.5 升到 2.0 m，再前进 | `(0.5,0,2.0)` 后 `(6.5,0,2.0)` | 第一道 `GATE_ALIGN` | 障碍无效/超时 `SAFE_HOLD` |
| `GATE_ALIGN` | 当前门的新鲜安全观测；完整 XYZ 到观测点；连续可见周期 | 观测搜索点或门前对齐点 | `GATE_CROSS` | 流超时/搜索耗尽 `SAFE_HOLD` |
| `GATE_CROSS` | 已锁存中心、视觉流仍新鲜、横向/高度在窗口 | 门后固定距离点 | 第二门 `GATE_ALIGN` 或 `QR_INSPECT` | 越窗/超时 `SAFE_HOLD` |
| `QR_INSPECT` | 同一 QR 标签 3 个不同图像周期 | `(13,0,1.2)` | `PAD_SEARCH` | 识别流失败 `SAFE_HOLD` |
| `PAD_SEARCH` | 匹配 QR 类别的 PAD 标签且位于合法候选区 | 三个候选点轮流 | `PAD_APPROACH` | 流失败 `SAFE_HOLD` |
| `PAD_APPROACH` | 新鲜匹配 PAD；目标估计不超时 | PAD 的 map 位置，z=1.2 | `LAND` | 估计过期 `SAFE_HOLD` |
| `LAND` | land 服务请求和低高度持续稳定 | 原地保持 | `DONE` | 20 s 超时 `ABORT` |
| `DONE` | 无 | 最后位置保持 | 终态 | 无 |
| `SAFE_HOLD` | 所有当前状态所需 blocker 清除并稳定 2 s | 当前安全位置 | 原状态或门区重新对齐 | 15 s 超时 `ABORT` |
| `ABORT` | 无恢复 | 保持并尝试降落 | 终态 | 无 |

`RING_ALIGN/RING_CROSS` 是备选模式。`RETURN_CORRIDOR` 只有状态名，配置中不允许开启。

## 10. 所有状态切换为什么只走 `_transition()`

如果每个 handler 直接写 `self.state = ...`，很容易漏掉：

- `state_since`；
- `state_version`；
- 新状态初始 goal；
- 门可见计数清空；
- SAFE_HOLD 的 resume state 和原因；
- ABORT 的终态和降落请求。

`_transition(new_state, now, reason)` 集中处理这些问题：

1. 验证新状态必须在 16 个接口状态中；
2. 保存旧状态和切换原因；
3. 设置 `state_since/state_version`；
4. 按新状态设置初始 goal；
5. 进入 SAFE_HOLD 时记录 `resume_state`、`hold_since`、`hold_reason`；
6. 进入 ABORT 时记录 `abort_reason` 并尝试降落；
7. 清空属于旧几何的可见计数，防止跨搜索点拼凑三帧。

**答辩短句：** `_transition()` 是状态版本、初始目标、恢复信息和日志的统一出口。

## 11. 公共飞行安全检查

`_flight_precheck()` 在每个正常飞行状态前执行：

| 检查 | 失败行为 |
| --- | --- |
| FCU 明确断连 | `ABORT` |
| `/mavros/state` 超过 1 s | `SAFE_HOLD` |
| 位姿 frame 不是 map、数值非法或超过 0.5 s | `SAFE_HOLD` |
| setpoint 反馈超过 0.5 s | `SAFE_HOLD` |
| 非起飞/降落阶段意外 disarmed | `ABORT` |
| 非降落阶段丢失 OFFBOARD | `SAFE_HOLD` |

任务节点不生产 setpoint，只能通过 `/mavros/setpoint_raw/target_local` 间接确认避障仍在输出。

## 12. 起飞、悬停、柱区

### INIT

不立即切模式，先确认三件事：

1. FCU 已连接；
2. 位姿是新鲜 map pose；
3. 避障 setpoint 已连续至少 1 s。

满足后请求 `OFFBOARD`。只有 `/mavros/state` 真正回报 `mode=OFFBOARD` 才进入 TAKEOFF，不把“请求成功”误当成“模式已经切换”。

### TAKEOFF

未解锁时请求 arming；解锁后目标一直为 `(0,0,1.2)`。进入目标容差后进入悬停。

### HOVER_3S

只要离开容差，`hover_since` 清空并重新计时。三秒是稳定悬停时间，不是进入容差前的时间。

### CROSS_OBSTACLES

要求障碍流有效，不是有障碍才飞：

- `valid=true, obstacles=[]`：表示可信地没看到近障碍，可继续；
- `valid=false` 或超时：表示感知不可信，进入 SAFE_HOLD。

先到 `(0.5,0,2.0)`，完整到点后再以强制 goal 更新前往 `(6.5,0,2.0)`。柱高约 1.5 m，2.0 m 是当前传感器边界下的安全航线，不是取消避障。

## 13. 随机首门布局

### 地图给本包什么

地图包发布一个原子参数：

```text
/mission_layout/gate1
  frame_id: map
  x: 门平面 map x
  y: 合法门道中心
  run_id: 本轮 roslaunch 标识
```

这不是 Gazebo 真值 Topic，而是登记过的地图布局接口。

### 为什么必须带 `run_id`

复用的 ROS Master 可能短暂残留上一轮参数。`run_id` 不匹配时状态是 `wait`，适配器继续轮询；只有当前 run 的完整参数内容非法才永久回落固定点并警告。

### 布局值怎样使用

首门观测点：

```text
x = gate1.x - 0.56 m
y = gate1.y
z = 1.60 m
```

布局只用于选择门前的安全观测位置，不产生 `PassageTarget.center`，也不产生 `visible=true`。

### 没有布局时

使用已标定回退点 `(8.05,2.50,1.60)`。参数缺失、旧 run 或部分缺字段都不能和默认值混成“半个布局”。

## 14. 六点门搜索

任务书把门道按 1 m 间隔分为三个合法位置。状态机使用两个高度 × 三条门道：

| 遍次 | lane 顺序 | 首门默认高度 | 第二门默认高度 |
| --- | --- | ---: | ---: |
| 第一遍 | 当前/中心、左、右 | 1.60 m | 2.28 m |
| 第二遍 | 当前/中心、左、右 | 2.28 m | 1.60 m |

每个点给 `gate_observation_search_timeout=6 s` 原地观察。目标缺失或 `visible=false` 只说明当前不能精确通过；只要视觉流仍新鲜 valid，可以移动到下一个几何航点。

以下情况不放宽：

- passage 流停发、超时或 `valid=false`：SAFE_HOLD；
- 六个点耗尽：SAFE_HOLD；
- 没有完整 XYZ 到观测点：不得锁存；
- 可见计数来自不同搜索点：切换点时必须清零。

## 15. “途中提示”hint 到底是什么

seed 2 的真实问题是：飞机还没到达搜索点 2，但视觉已经从当前位置连续稳定看到门。旧逻辑坚持“先到点才算”，于是 6 秒后换点并清零，错过已经可见的门。

当前逻辑：

1. 当前门已经取得连续 `visible_cycles` 个新鲜可见周期；
2. 飞机仍未到当前搜索点；
3. 视觉中心能对应到三条任务书合法门道之一；
4. 把下一次观测目标 y 改到该合法门道；
5. 清零观测计时和可见计数；
6. 飞机仍要完整 XYZ 到新观测点；
7. 在那里重新取得连续 3 个不同 image stamp。

因此 hint 只是“下一站选择哪个合法门道”，不是直接锁存、不是直接穿越、不是利用真值抄近路。

最终证据：

- seed 42 在 30.85 s 实际触发；
- seed 2026 在 32.00 s 实际触发；
- seed 2 PASS 架次没有触发 hint，PASS 来自正常搜索点 4 的三帧锁存；这证明 hint 无回归，但不把 seed 2 写成 hint 端到端证据。

## 16. 三个不同图像 stamp 为什么重要

`_track_passage_visibility()` 只把以下数据计入连续可见：

- passage 数组 `valid=true`；
- 数组 stamp 新鲜；
- 目标 kind 与当前 `passage_mode` 一致；
- target index 是当前门；
- target `visible=true`；
- 新图像 stamp 与上一次不同。

重复回调、latch 重读、同一张图多次处理都不会变成新周期。5 Hz 图像下 3 个周期约 0.6 秒，不是三秒。

任何无匹配或 `visible=false` 都会清空计数；切换布局、搜索点或门的 index 也必须清空，防止旧点两帧加新点一帧凑成三帧。

## 17. 对齐、锁存与有界穿越

### 为什么看见门还不能直接穿

视觉近门时可能失锁，且“看见中心”不等于飞机已经在正确横向和高度。因此必须先在安全观测点完成完整 XYZ 到位。

### 锁存什么

连续可见周期达标后，`gate_cross_center` 保存：

```text
(target.x, target.y, align_z)
```

首门和第二门对齐 z 默认都是 1.60 m。

### 先到哪里

门前对齐：

```text
(center.x - 0.8, center.y, center.z)
```

`_update_committed_gate_alignment()` 不再要求目标持续 `visible=true`，但 passage 流仍必须新鲜 valid，避免在视觉节点已崩时盲飞。

### 再怎样穿

`_update_passage_cross()` 沿 map `+x` 前往：

```text
(center.x + 0.8, center.y, center.z)
```

允许的小窗口：

- 横向偏差 ≤ 0.35 m；
- 高度偏差 ≤ 0.15 m；
- passage 流必须新鲜 valid。

超过横向或高度窗口，不更新旧中心继续走，而是撤下本次穿越路径并进入 SAFE_HOLD。

## 18. 越窗后为什么重新对齐

安全位置可能已经在门外横向偏移，旧的 CROSS 恢复 blocker 永远无法满足。固定逻辑原本会一直保持到 15 s 后 ABORT。

`_retry_passage_alignment()` 做：

1. 将当前门 alignment lock 清零；
2. 清除 `gate_cross_center`；
3. 搜索点归零；
4. 清空 hint 和可见计数；
5. 设置 `realign_after_cross=True`；
6. 进入 SAFE_HOLD；
7. 把 resume state 改为 `GATE_ALIGN`。

特殊恢复规则只在这条路径允许“新鲜 valid 的空 passage 数组”恢复回观察搜索。普通 SAFE_HOLD 仍要求当前可见目标，不能借这条规则放宽其他阶段。

## 19. SAFE_HOLD 数据流

### 进入时

`_transition(SAFE_HOLD)`：

- 保存 `resume_state`；
- 保存 `hold_since`、`hold_reason`；
- 目标改为当前位姿；
- `recovery_ready_since` 清空。

避障节点看到 `/mission/state=SAFE_HOLD` 后使用自己的预测锚定和保持逻辑。

### 收集中

`_recovery_blockers()` 根据中断状态检查：

- FCU 状态；
- map 位姿；
- setpoint 反馈；
- armed 与 OFFBOARD；
- 障碍 valid/fresh；
- passage 流 fresh/valid；
- QR/PAD recognition 流；
- 当前目标是否可见；
- CROSS 是否仍在 committed 横向/高度窗口；
- PAD 是否有新鲜匹配。

### 去抖

所有 blocker 清除后，`recovery_ready_since` 开始计时。bringup 默认要求连续 2 s 保持清除；任一 blocker 重现，计时归零。

这修复了 seed 2026 的 `GATE_CROSS <-> SAFE_HOLD` 快速闪断：每次重入都重锚定，会逐步把悬停位置带偏。

### 退出

- 普通情况：回 `resume_state`；
- 越窗路径：回 `GATE_ALIGN`；
- 已经确实越过门平面且仍在横向/高度窗口：`_gate_cleared_in_hold()` 可直接确认完成当前门；
- 15 s 仍不恢复：`ABORT`。

## 20. QR、PAD、LAND

### QR

`_update_qr_inspect()`：

1. 识别流必须新鲜 valid；
2. 飞机必须在二维码上方目标容差内；
3. 一批结果中只能有一个 `qr:*`；
4. 同一个标签才增加 count；
5. 重复 stamp 不增加；
6. 3 次后保存 `qr_category` 并进 `PAD_SEARCH`。

空数组是合法输入，但会中断 QR 连续计数。

### PAD_SEARCH

搜索顺序：

```text
(15.0, 2.0) -> (15.0, 0.0) -> (15.0, -2.0)
```

只接受 `pad:<qr_category>`。每点至少等待 `pad_search_dwell`，没有结果就循环下一候选。

### PAD_APPROACH

匹配目标必须在三个候选点之一 `pad_match_tolerance=0.8 m` 范围内。

区外同名标签即使类别正确也拒绝，防止二维码或噪点被当成地面图片。进入 LAND 前，最新识别批次必须仍有新鲜匹配。

### LAND

调用 land Service；位姿高度 ≤ 0.15 m 且稳定 1 s 后进入 DONE。20 s 不完成则 ABORT。

## 21. ABORT 与 DONE

### ABORT

不可恢复事件：

- FCU 断连；
- ROS time 回退；
- map 位置跳变超过阈值；
- Service 连续失败达到上限；
- SAFE_HOLD 超时；
- 起飞解锁、OFFBOARD 或降落动作超时。

ABORT 不再被普通输入恢复解除；只要飞控连接且已解锁，适配层继续请求 land。

### DONE

DONE 是终态。它证明状态机完成流程，不自动证明视觉答案或真实落点正确；验收仍要核对 seed 的 QR、PAD 类别和 Gazebo/录包真值。

## 22. 关键函数速查

| 函数 | 为什么存在 |
| --- | --- |
| `MissionStateMachine.update()` | 每 tick 唯一决策入口 |
| `_begin_tick()` | 检查 ROS time、接收输入 |
| `_accept_latest_inputs()` | 把排队消息变成最新状态 |
| `_check_global_failures()` | Service 和 map 跳变终止条件 |
| `_flight_precheck()` | 所有正常飞行状态共用的安全门 |
| `_dispatch_active_state()` | 把状态映射到 handler |
| `_update_cross_obstacles()` | 障碍有效性、2 m 爬升、穿柱区 |
| `_update_passage_align()` | 门搜索、hint、锁存、对齐 |
| `_update_committed_gate_alignment()` | 锁存后不再依赖近门 visible |
| `_update_passage_cross()` | 有界穿越和越窗检测 |
| `_retry_passage_alignment()` | 越窗后丢弃旧中心、准备重新搜索 |
| `_gate_cleared_in_hold()` | 在 SAFE_HOLD 中确认确实已过门 |
| `_gate_observation_pending()` | 要求完整 XYZ 到达观测点 |
| `_track_passage_visibility()` | 只统计不同 stamp 的新鲜可见周期 |
| `_current_passage_target()` | 校验当前 kind/index/visible |
| `_update_qr_inspect()` | 三周期 QR 确认 |
| `_update_pad_search()` | 三候选搜索和类别匹配 |
| `_update_pad_approach()` | 候选区、新鲜度和 near-target 复核 |
| `_update_safe_hold()` | blocker 去抖与恢复/终止 |
| `_recovery_blockers()` | 当前中断状态的完整恢复条件 |
| `_transition()` | 状态变化唯一出口 |
| `MissionNode.run()` | ROS 主 tick 和发布/Service 调度 |

## 23. 测试应该怎么讲

### 当前生产代码基线可重复执行

在 `ef1e4fb` 当前文档工作区实际执行：

```bash
python src/mission_control/test/test_state_machine.py
python src/mission_control/test/test_evaluation_contract.py
```

结果：

- 状态机与 ROS/ mock 边界：`61/61`；
- 启动与仓库资产契约：`6/6`。

### VM 包级证据

两个最终修复叠加后，VM 上 `catkin_make run_tests_mission_control` 为 `67/67`，即 61 个状态机/边界测试加 6 个启动契约测试。

### CI

最终 `ef1e4fb` CI run `47491585056` 通过。

### 必须区分历史数字

`cdda418` 的历史记录包含：

- 全工作区 258 tests；
- 旧三 seed 完成时间；
- 旧落点/净空结果。

这些可以讲“历史阶段曾达到”，不能说成 `ef1e4fb` 上重新跑出的最终数字。最终整机证据使用 `b8afaae` 的 42/7/2026 和 seed2。

## 24. 真实失败案例怎样解释

### 案例 1：首门固定点看不到随机门

现象：门在其他合法门道，固定观测点长时间没有稳定目标。

根因：视觉不是唯一问题，任务搜索航点只覆盖单一几何位置。

修复：地图布局参与门面前距离；六点搜索覆盖两高度×三合法门道；仍只从视觉获得中心。

### 案例 2：刚看到一帧就前进，随后失锁

根因：单帧 visible 被当成稳定目标，且只要越过观测 x 就离开观测阶段。

修复：`_gate_observation_pending()` 同时检查 XY/Z；`_track_passage_visibility()` 要求不同 stamp；锁存后只走到门前固定对齐点。

### 案例 3：seed 2 已稳定看到门但仍错过

根因：飞机未到旧搜索点时，handler 持续 return，计数随后被搜索点切换清空。

修复：稳定 sighting 只重定向到合法 lane，仍重新到点、重新计数；最终 seed 42/2026 实际触发。

### 案例 4：越窗后 SAFE_HOLD 等到 ABORT

根因：恢复要求同一 CROSS blocker，而安全位置本来就在窗外。

修复：越窗时撤下旧中心，SAFE_HOLD 恢复回 GATE_ALIGN；允许新鲜有效空 passage 重新搜索。

### 案例 5：seed 2026 两次门区振荡

根因：视觉短暂断流使状态闪断，每次 SAFE_HOLD 重新锚定并累积漂移。

修复：#110 要求 blocker 连续 2 s 清除；规划侧 #109/#112 保持预测锚点和 episode 闩锁；#113 修复第二门错侧。

### 案例 6：PAD 把二维码附近图案当成图片

根因：类别模型单独输出，缺少任务几何上下文。

修复：任务层只接受 QR 对应类别，且必须在三个候选区之一；LAND 前再次检查最新匹配。

## 25. 十二个答辩问答

### 1. 为什么不直接在 `mission_node.py` 写 if/else？

> 消息回调与任务决策会耦合，测试必须启动 ROS，异常时序难复现。纯状态机可以在没有 ROS 的机器确定性地跑 61 项测试，适配层只做通信。

### 2. 这些状态是不是硬编码了一条路线？

> 有固定比赛主线，但每个状态都有明确输入条件和安全出口。随机门通过布局和搜索点适配，任务目标不是 Gazebo 写死的唯一路径。

### 3. 为什么 goal 是 latch 的？

> 晚启动的避障节点也能立刻拿到当前目标。latch 不等于目标永久有效，避障仍按 state/goal 更新和任务状态控制。

### 4. 为什么任务节点也要订阅 setpoint feedback？

> 本节点不发布 setpoint，但要在切 OFFBOARD、继续任务和 SAFE_HOLD 恢复前确认避障控制流仍活着。这是健康检查，不是任务节点接管控制。

### 5. 为什么 `valid=true, obstacles=[]` 不算故障？

> 点云正常处理了一帧但确实没有近障碍。若把有效空数组也当故障，飞机离开柱区后无法正常前进。`valid=false` 才表示你不知道。

### 6. 为什么门 visible=false 时还能走到搜索点？

> 这时没有精确穿越，只是沿任务书固定几何航点寻找可观测位置。输入流仍必须 valid/fresh，六个点耗尽就悬停。

### 7. 为什么锁存后近门可以 visible=false？

> 近平面失锁是相机 FOV 的已知现象。只有在完整 XYZ 到位和连续三帧后才允许一次固定方向、固定距离、横向/高度受限的穿越；视觉流失效仍会停。

### 8. 如何避免一张图被算成三帧？

> `_track_passage_visibility()` 比较 passage 数组 stamp，QR 还比较每个 batch 的 stamp；重复或时间回退不增加计数。

### 9. 为什么 hint 不是使用真值？

> hint 来自视觉 target 的 y 与三条任务书合法门道的匹配，只用于选择下一搜索点；地图布局也不直接产生可见中心和穿越目标。最终仍要重新到点、重新三帧。

### 10. SAFE_HOLD 为什么不是简单悬停？

> 悬停只是一个动作。状态机还要记录中断状态、逐状态检查恢复输入、连续去抖、处理越门特殊路径，并在不可恢复时 ABORT。避障侧还要保证锚点稳定。

### 11. seed 42/7/2026 PASS，为什么还说有风险？

> 三个不同布局证明主线不是单例，但不是全布局统计。近柱原始回波、近门可见性和控制时序仍是边界，且没有完成 10-seed 或全部注入实验。

### 12. 你们团队怎么证明不是“看起来能飞”？

> 每条结论绑定 commit、seed、状态、感知输入、setpoint 或真值。纯逻辑、CI、回放、单 seed 和多 seed 分等级；真值只用于离线判卷，生产链禁止订阅。

## 26. 五分钟代码演示路径

### 第一站：`mission_state_machine.py`

打开 `update()`：

> 这里能看到每次 tick 的顺序。输入先进来，全局故障先判断，再走 INIT/SAFE_HOLD 等特殊状态，正常飞行统一过 `_flight_precheck()`。

### 第二站：`_update_cross_obstacles()`

> `valid` 和 freshness 决定是否安全；然后先爬升再前进。这里没有读 Gazebo 障碍真值。

### 第三站：`_update_passage_align()`

> 注意两个分支：尚未锁存时做几何搜索和完整 XYZ/三帧确认；已锁存时进入 `_update_committed_gate_alignment()`，不再要求 near-plane visible。

### 第四站：`_track_passage_visibility()`

> 这里能看到不同 stamp 条件。切换任何搜索几何时，调用方会清除计数。

### 第五站：`_update_passage_cross()` 与 `_retry_passage_alignment()`

> 先检查横向/高度窗口，再设门后目标；越窗则撤下旧中心并 SAFE_HOLD 重新对齐。

### 第六站：`_update_safe_hold()` 与 `_recovery_blockers()`

> 先收集完整 blocker，再要求连续 2 秒清除。不是一帧恢复就继续。

### 第七站：`mission_node.py` 的 `run()`

> 20 Hz 更新状态；state/goal 由版本变化和周期决定是否发布；ServiceRequest 在这里真正发给 MAVROS。

### 第八站：静态边界测试

打开 `test_production_publishers_and_forbidden_interfaces`：

> 测试直接读取源码，确保生产节点只有两个 Publisher，不出现 setpoint 发布和测试真值订阅。

## 27. 必须背下来的六句话

1. 状态机决定目标和阶段，规则集中在 `mission_state_machine.py`；ROS 收发只在 `mission_node.py`。
2. mission_control 只发 goal/state，避障是唯一 setpoint 发布者。
3. 门观测必须完整 XYZ 到安全点，并取得 3 个不同图像时间戳的连续可见周期。
4. 锁存后只做一次固定方向、固定距离、横向/高度受限的穿越；越窗就撤下旧路径重新对齐。
5. SAFE_HOLD 先记录中断状态、检查新鲜输入、连续去抖 2 秒，15 秒不恢复才 ABORT。
6. 最终核心三 seed 是 3/3，不是 10/10；门环双项、近柱零回波和全部注入实验都没有宣称完成。

## 28. 最不能说的错误结论

| 不要说 | 因为 |
| --- | --- |
| “latch 了，所以旧门中心还能用。” | 仍按 stamp 检查时效，旧流会 SAFE_HOLD。 |
| “valid=true 没有障碍就一定是安全。” | 它只表示这一帧可信空结果；近柱零回波是传感器边界。 |
| “视觉说可见就直接穿。” | 还要完整 XYZ、连续不同 stamp、锁存、门前对齐和窗口检查。 |
| “DONE 就自动拿满视觉分。” | 还要验证 QR/PAD 和真实落点。 |
| “最终候选已跑完 10 seed。” | 完成的是核心 42/7/2026 三 seed。 |
| “历史 258 tests 是 final commit 的测试数。” | 258 属于历史 `cdda418`。 |
| “枚举里有 RETURN_CORRIDOR 就实现了双项。” | 配置明确拒绝开启，终态 handler 直接 ABORT。 |

## 29. 交接检查

- [ ] 能画出四条数据流并指出唯一 setpoint 所有者。
- [ ] 能从一个 ROS 消息 callback 追到 dataclass 和 `update()`。
- [ ] 能解释 16 个状态中的 12 个主线/安全状态。
- [ ] 能用三十秒讲清动态首门和六点搜索。
- [ ] 能用三十秒讲清完整 XYZ、三 stamp、锁存和有界穿越。
- [ ] 能解释 hint 不绕过视觉确认。
- [ ] 能解释越窗后为什么回 GATE_ALIGN。
- [ ] 能解释 blocker 去抖和 ABORT 超时。
- [ ] 能说清 61/61、6/6、67/67、258 tests 分别属于什么证据层级。
- [ ] 能在 5 分钟内按第 26 节顺序打开并解释真实代码。
