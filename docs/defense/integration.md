# 集成答辩指南

> 深读版：[mission_control 零基础答辩与代码讲解手册](../../src/mission_control/docs/defense-guide.md)
>
> 本文用于十分钟团队演示和集成负责人单独答辩。

## 1. 30 秒开场

> 我负责把点云、视觉、避障和飞控串成一条可判定、可恢复的任务链。`mission_state_machine.py` 只做任务决策，`mission_node.py` 只做 ROS 消息和服务适配；任务节点发布目标与状态，避障是唯一 setpoint 发布者。我们不是以“所有脚本都启动了”作为集成成功，而是以同一 seed 下感知、状态、控制输出和最终 DONE 能对应起来作为证据。

## 2. 我负责什么

| 工作 | 具体内容 | 证据 |
| --- | --- | --- |
| 任务状态机 | 16 个接口状态、目标、迁移、失败恢复 | `mission_state_machine.py` |
| ROS 适配 | 六个订阅、两个 Publisher、三个 MAVROS Service | `mission_node.py` |
| 完整启动 | 地图、视觉、点云、避障、任务一次接入 | `bringup.launch` |
| 门区集成 | 动态首门、六点搜索、hint、越窗重新对齐 | #106/#107/#111/#114 |
| 安全恢复 | 滞回 blocker、2 s 去抖、ABORT 边界 | #110 |
| 多 seed 验收 | 42/7/2026 和 seed2 原图架次 | `validation.md` |
| 共享接口 | `docs/interfaces.md`、地图布局服务 | run_id 原子参数、消息语义 |

我不负责：

- 识别门、QR 或图片；
- 从 Livox 点云拟合柱体；
- 生成底层 setpoint；
- 订阅 Gazebo 或 `/mission/qr_text` 真值控制飞机。

## 3. 输入输出

### 输入

| Topic | 用途 | 失败时 |
| --- | --- | --- |
| `/mavros/local_position/pose` | map 位姿 | 无效/0.5 s 超时 SAFE_HOLD |
| `/mavros/state` | 连接、解锁、模式 | 1 s 超时 SAFE_HOLD；断连 ABORT |
| `/mavros/setpoint_raw/target_local` | 检查避障流存活 | 0.5 s 超时 SAFE_HOLD |
| `/pointcloud/obstacles` | 柱区状态 | invalid/fresh 失败 SAFE_HOLD |
| `/vision/passage_targets` | 门环可见性和中心 | 流 invalid/超时 SAFE_HOLD |
| `/vision/recognitions` | QR/PAD | 流 invalid/超时 SAFE_HOLD |

### 输出

| Topic/Service | 类型 | 规则 |
| --- | --- | --- |
| `/mission/goal` | PoseStamped | map 系，latch，不发布 setpoint |
| `/mission/state` | String | 变化立即、约 1 Hz 重复、latch |
| `/mavros/set_mode` | Service | 请求 OFFBOARD |
| `/mavros/cmd/arming` | Service | 解锁 |
| `/mavros/cmd/land` | Service | 请求降落 |

静态测试 `RosBoundaryTest.test_production_publishers_and_forbidden_interfaces` 会检查生产节点只有这两个 Publisher，且没有订阅 Gazebo 真值或 `/mission/qr_text`。

## 4. 架构：纯逻辑层 + ROS 适配层

### `mission_state_machine.py`

- 不 import `rospy`；
- 输入 `PoseSample`、`ObstacleBatch`、`PassageBatch`、`RecognitionBatch` 等 dataclass；
- 输出 `Goal`、状态和 `ServiceRequest`；
- 可在没有 ROS/Gazebo 的机器确定性运行测试。

### `mission_node.py`

- 从 ROS 私参构造 `MissionConfig`；
- 回调只做消息转换和缓存；
- 约 20 Hz 调 `machine.update(now)`；
- 状态版本变化或 1 秒重复时发布 state；
- goal 版本变化时发布 goal；
- 同步调用三个 MAVROS Service，再把成功/失败回填。

**答辩短句：** 任务决定和通信解耦后，状态机可以测，ROS 层可以静态审计，异常也不会藏在回调里。

## 5. 一次 tick 的准确顺序

```text
update(now)
 -> _begin_tick
    检查 ROS time、接收输入
 -> _take_pending_recognitions
    每个图像批次只消费一次
 -> _check_global_failures
    Service 连续失败、map 跳变
 -> INIT/SAFE_HOLD/ABORT/DONE 分支
 -> _flight_precheck
    FCU、pose、setpoint、armed、OFFBOARD
 -> _dispatch_active_state
    运行当前状态 handler
```

每个 handler 只回答：

1. 当前在等什么；
2. 当前 goal 是什么；
3. 什么条件换成哪个状态；
4. 输入失败是否 SAFE_HOLD/ABORT。

## 6. 主状态表

| 状态 | 进入后做什么 | 正常离开 |
| --- | --- | --- |
| INIT | 等飞控、map pose、连续 1 s setpoint，请求 OFFBOARD | TAKEOFF |
| TAKEOFF | 解锁，到 `(0,0,1.2)` | HOVER_3S |
| HOVER_3S | 容差内累计三秒 | CROSS_OBSTACLES |
| CROSS_OBSTACLES | 要求障碍 valid/fresh；先到 `(0.5,0,2.0)`，再穿到 x=6.5 | GATE_ALIGN |
| GATE_ALIGN | 动态观测点/六点搜索；完整 XYZ 到点；三不同 stamp 锁存 | GATE_CROSS |
| GATE_CROSS | 以锁存中心做有限穿越；检查横向/高度窗口 | 下一门或 QR_INSPECT |
| QR_INSPECT | 同标签三不同图像周期 | PAD_SEARCH |
| PAD_SEARCH | 三图片区搜索 QR 对应类别 | PAD_APPROACH |
| PAD_APPROACH | 候选区/类别/新鲜度；LAND 前复核 | LAND |
| LAND | 调 land；低高度稳定 1 s | DONE |
| SAFE_HOLD | 保存中断状态，等所有 blocker 连续清除 2 s | 原状态/重新对齐 |
| ABORT | 记录终止原因，能降落时请求 land | 终态 |

`RETURN_CORRIDOR` 只保留名字，`MissionConfig.validate()` 会拒绝开启。

## 7. 单出口 `_transition()`

状态不能由各 handler 随意赋值。`_transition()` 统一负责：

- 验证新状态在接口集合；
- 更新 `state_since` 和 `state_version`；
- 设置新状态初始 goal；
- SAFE_HOLD 保存 `resume_state`、进入时刻和原因；
- ABORT 保存原因并请求降落；
- 切换观测几何时清空可见计数。

这样 ROS 层只需要观察版本号，测试也只需检查统一出口，不会出现“状态变了但 goal/日志没变”的分裂。

## 8. 动态首门与六点搜索

### 输入

地图包发布：

```text
/mission_layout/gate1
  frame_id = map
  x = 门平面 map x
  y = 合法门道中心
  run_id = 本轮启动标识
```

### 校验

`MissionNode.try_load_layout_gate1()`：

- 参数缺失或 run_id 未到：继续轮询；
- 旧 run_id：状态 `wait`，不永久锁 fallback；
- 当前 run 但 frame/数值/范围/lane 非法：一次性 warn，整组回退固定点；
- 当前 run 合法：只采纳一次，之后不热更新。

### 使用

```text
observe_x = gate1.x - 0.56
observe_y = gate1.y
observe_z = 1.60
```

布局只决定安全观测点，不产生可见中心、不直接作为穿越目标。

### 搜索

两个高度 × 三条合法 lane，每点最多 6 秒。首门从 1.60 m 到 2.28 m，第二门从 2.28 m 到 1.60 m。passage 流失效或六点耗尽进入 SAFE_HOLD。

## 9. 稳定途中 hint

真实失败：飞机还没到搜索点，但已经稳定看到当前门；旧逻辑持续 return，到超时换点后把计数清零。

当前逻辑：

1. 当前门已有连续 `visible_cycles` 个新鲜可见；
2. 飞机尚未完整到当前搜索点；
3. 视觉中心对应到任务书三条合法 lane 之一；
4. 下一观测目标改到该 lane；
5. 观测计时和可见计数清零；
6. 仍要完整 XYZ 到点；
7. 重新取得三个不同 stamp。

hint 不是直接锁存或直接穿越，也不是读取真值。

三 seed 中 seed 42 和 2026 实际触发；seed2 PASS 的正常路径则来自搜索点 4 三帧锁存。

## 10. 三个不同 stamp 与锁存

`_track_passage_visibility()` 只累计：

- passage 数组 `valid=true` 且新鲜；
- 当前 kind/index；
- `visible=true`；
- 新 stamp != 上一次 stamp。

重复回调、latch 重读不增加计数。搜索点、布局或门 index 变化时清空，不能用“旧点 2 帧 + 新点 1 帧”拼成 3 帧。

达到周期后保存：

```text
center = (target.x, target.y, align_z)
```

因此后续不再把每次视觉中心漂移直接送进控制。

## 11. 对齐和有界穿越

### GATE_ALIGN

未锁存：

- 先到安全观测点；
- 完整 XY/Z 到位后才允许锁存；
- 连续 3 个不同图像 stamp。

锁存后：

- `_update_committed_gate_alignment()` 前往 `(center.x-0.8, center.y, center.z)`；
- 不再要求近门 `visible=true`；
- passage 流仍必须 valid/fresh。

### GATE_CROSS

目标为 `(center.x+0.8, center.y, center.z)`。

停止条件：

- passage 流超时/无效；
- 横向偏差 > 0.35 m；
- 高度偏差 > 0.15 m；
- 没有 committed center；
- 近平面 `visible=false` 本身不改写中心。

越窗不是“继续用旧中心”，而是撤下本次路径。

## 12. 越窗后重新对齐

`_retry_passage_alignment()`：

1. 清当前门 alignment lock；
2. 清 `gate_cross_center`；
3. 搜索点、hint 和可见计数归零；
4. 设置 `realign_after_cross`；
5. SAFE_HOLD；
6. resume 改 `GATE_ALIGN`。

安全位置可能看不到门，因此这条专用路径允许“新鲜 valid 空 passage”恢复回搜索。普通 SAFE_HOLD 仍要求可见目标，不能把这条特例扩大到其他阶段。

## 13. SAFE_HOLD 与 ABORT

恢复 blocker 按中断状态变化，可能包括：

- FCU、map pose、setpoint；
- armed、OFFBOARD；
- obstacle valid/fresh；
- passage fresh/valid；
- 当前目标可见；
- CROSS committed 窗口；
- recognition stream；
- PAD 最新匹配。

所有 blocker 清除并连续保持 `safe_hold_recovery_dwell=2.0 s` 才恢复。任一 blocker 重现，计时归零。

超过 `safe_hold_abort_timeout=15.0 s` 则 ABORT。ABORT 仍尝试请求 land，不会自动恢复。

## 14. QR、PAD、LAND

### QR

- 到 `(13,0,1.2)`；
- recognition 流 valid/fresh；
- 每批只能有一个 `qr:*`；
- 相同类别连续三次且 stamp 不同；
- 保存类别。

### PAD

- 依次到 `(15,2)`、`(15,0)`、`(15,-2)`；
- 只接受 `pad:<QR类别>`；
- 位置必须在三候选点之一 0.8 m 内；
- 进入 LAND 前最新批次仍要有新鲜匹配。

这解决二维码被模型误判成图片后直接降落的风险。

### LAND

调用 `/mavros/cmd/land`。高度 ≤ 0.15 m 并保持 1 s 后 DONE；20 s 未完成 ABORT。

## 15. 最终结果

### 代码与测试

- 最终生产代码基线 `ef1e4fb`；
- CI run `47491585056` 通过；
- 当前工作区重新执行：61/61 状态机、6/6 启动契约；
- VM 包级：mission_control 67/67（两最终修复叠加后）。

### 整机

| seed | QR | 时间 | 结果 |
| ---: | --- | ---: | --- |
| 42 | `doubao` | 69.60 s | DONE，30.85 s hint |
| 7 | `qianwen` | 73.50 s | DONE |
| 2026 | `pangu` | 75.45 s | DONE，32.00 s hint，#113 后两门错侧 0 |
| 2 | `doubao` | 92.85 s | 原图诊断 PASS |

最终候选 `b8afaae` 与 `ef1e4fb` 生产代码一致，差异只在文档。

## 16. 必须区分的历史证据

`cdda418` 历史记录：

- 全工作区 258 tests；
- 旧三 seed 时间；
- 落点 `0.145/0.221/0.117 m`；
- 柱体净空 `0.597/0.703/0.677 m`。

这些能说明历史阶段完成过构建和多 seed 闭环，但不能自动说最终 `ef1e4fb` 再次得到同样数字。

最终三 seed 的当前结论是“DONE、QR 类型和状态时序”；全量真值落点/碰撞重测没有在收尾阶段再次执行。

## 17. 关键失败故事

### 固定观测点错过随机门

修复：布局 → 安全观测点；两高度三 lane 六点搜索。

### 单帧 visible 就进入精确阶段

修复：完整 XYZ + 3 个不同 stamp。

### near-plane 可见性断流

修复：稳定锁存后只完成一次有界穿越，视觉流仍须新鲜。

### 越窗后在 SAFE_HOLD 死锁

修复：撤下旧中心，恢复回 GATE_ALIGN 重新搜索。

### 已稳定看到门但未到旧点

修复：hint 到合法 lane，再完整到点和重新计数。

### 门区振荡和漂移

修复：2 s 恢复去抖 + 避障预测锚定/episode 闩锁 + #113 视觉错侧。

## 18. 低风险现场演示

```bash
python3 src/mission_control/test/test_state_machine.py
python3 src/mission_control/test/test_evaluation_contract.py
```

预期：

```text
Ran 61 tests ... OK
Ran 6 tests ... OK
```

随后展示最终三 seed 表、seed 2 Release 和已知边界。默认不现场启动 Gazebo。

代码演示路径：

1. `States`；
2. `update()`；
3. `_update_passage_align()`；
4. `_track_passage_visibility()`；
5. `_update_passage_cross()`；
6. `_retry_passage_alignment()`；
7. `_update_safe_hold()`；
8. `MissionNode.run()`；
9. `test_production_publishers_and_forbidden_interfaces`。

## 19. 评委会追问

### 为什么状态机不用 ROS action 或 behavior tree？

> 当前任务状态有限、接口固定，纯 Python 状态机已能表达完整等待/迁移/恢复，而且能在无 ROS 环境做确定性回归。核心价值在语义和证据，不在框架名称。

### 为什么 map 布局不是作弊？

> 布局只提供门面的任务几何，算安全观测位置；必须靠视觉连续可见才能锁存。Gazebo 真值和视觉中心都没有作为控制捷径。

### 为什么 SAFE_HOLD 分成任务层和避障层？

> 任务层负责决定状态和 blocker，避障层负责把状态变成连续 setpoint。任务层不能直接发控制，避障也不能修改任务。

### 为什么 hint 不直接用视觉中心穿越？

> 因为视觉可能在近门漂移或失锁，飞机也可能还没到安全高度和横向位置。hint 只选下一 lane，完整 XYZ 和三帧必须重做。

### 为什么越窗不直接回原 CROSS？

> 飞机在安全位置已经在旧穿越窗口外，回原状态永远过不了 blocker。撤下旧路径、回 ALIGN 重新观测才符合安全语义。

### 为什么 seed 2026 修复后仍只跑三 seed？

> 修复需要同时检查动态门、错侧和恢复，最终 42/7/2026 已覆盖三类关键现象。用户和团队决定停止昂贵扩展，因此不宣称 10 seed。

## 20. 8–10 分钟结构

| 时间 | 内容 |
| --- | --- |
| 0:00–0:40 | 任务和四人数据流 |
| 0:40–1:40 | 两文件架构、唯一 setpoint 边界 |
| 1:40–2:40 | INIT、悬停、柱区 |
| 2:40–4:40 | 动态首门、hint、三 stamp、锁存、有界穿越 |
| 4:40–5:50 | 越窗重对齐、SAFE_HOLD、恢复去抖 |
| 5:50–6:50 | QR、PAD、LAND |
| 6:50–7:50 | 61/6、最终三 seed、seed2 |
| 7:50–8:40 | 失败案例和修复 |
| 8:40–9:30 | 残余风险与证据等级 |
| 9:30–10:00 | 总结 |

## 21. 必须记住

1. 任务状态机发 goal/state，不发 setpoint。
2. 所有迁移走 `_transition()`。
3. 门必须完整 XYZ + 3 个不同图像 stamp。
4. 锁存后只做一次有界穿越；越窗回 ALIGN。
5. SAFE_HOLD 需要连续 2 s 无 blocker，15 s 不恢复 ABORT。
6. 三 seed 是 3/3，不是 10/10。
7. 258 项、旧落点和净空属于历史 `cdda418`。
8. 门环双项未启用，近柱原始零回波未修复。
