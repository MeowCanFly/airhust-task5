# planning_avoidance 答辩与代码讲解手册

> 本文面向第一次接触 ROS、无人机控制或本仓库的队友。目标不是只列结论，而是让读者能
> 从输入 topic 开始，逐步解释到最终 PX4 收到的 `PositionTarget`，并能独立完成代码演示。
>
> 当前代码基线：`ef1e4fb`。本文是规划模块当前完整的教学与答辩材料；历史验收快照另见
> `docs/FINAL_REPORT.md`。

## 1. 先用一句话理解本模块

`planning_avoidance` 是一个 ROS1 节点。它持续读取任务目标、任务状态、无人机位姿和
圆柱障碍，用人工势场法（APF）计算下一时刻应该向哪里飞，再把结果转换成
`/mavros/setpoint_raw/local`，由 MAVROS 和 PX4 执行。

它不决定“现在该去门还是去二维码”；这是 `mission_control` 的职责。它也不识别门、
二维码或柱子；这些分别由视觉和点云节点负责。规划节点只回答：

```text
已知目标、当前位置、当前任务阶段和障碍，
这一拍应该输出什么位置增量、速度、z 速度和 yaw？
```

## 2. 零基础术语

| 术语 | 通俗解释 |
| --- | --- |
| ROS node | 一个持续运行的小程序 |
| topic | 带名字的消息通道，例如 `/mission/goal` |
| callback | 收到某 topic 新消息时自动执行的函数 |
| timer | 固定周期执行的函数，本节点默认 30 Hz |
| setpoint | 给飞控的目标指令，不等于无人机当前真实位姿 |
| APF | 人工势场法：目标产生“拉力”，障碍产生“推力” |
| map / ENU | 以起飞点为原点的地图坐标，x 东、y 北、z 上 |
| yaw | 机头绕 z 轴的朝向 |
| valid | 感知消息是否可信；false 时障碍内容必须丢弃 |
| SAFE_HOLD | 状态机要求原地安全保持 |
| 预测锚点 | 根据入场速度提前估计的悬停停止点 |
| episode | 同一道门/同一任务目标附近的一次连续处理区间 |

## 3. 模块在整机链路中的位置

```text
mission_control
  ├─ /mission/goal ─────────────┐
  └─ /mission/state ────────────┤
                                ▼
perception_pointcloud ── /pointcloud/obstacles ── planning_avoidance
                                                       │
MAVROS ── /mavros/local_position/pose ─────────────────┤
MAVROS ── /mavros/state ───────────────────────────────┤
                                                       ▼
                                      /mavros/setpoint_raw/local
                                                       │
                                                       ▼
                                                     MAVROS
                                                       │
                                                       ▼
                                                      PX4
```

### 为什么它是唯一 setpoint 发布者

如果视觉、状态机和避障都直接发布 setpoint，PX4 会收到多个互相矛盾的速度/位置指令，
无法判断哪一个是最终控制意图，也会出现某一拍突然跳回旧目标的问题。

本包是唯一发布者，因此：

1. 所有控制意图先经过同一个安全门。
2. 位姿、状态、目标、障碍的优先级只有一套实现。
3. 即使任务暂时没有有效状态，也持续输出稳定的零速保持流，供 OFFBOARD 预检。
4. mode、arming、landing 仍由 `mission_control` 调用 MAVROS 服务，规划节点不越权。

## 4. 从输入到输出的逐阶段数据流

### 4.1 五个输入回调

#### `/mavros/local_position/pose` → `_on_pose`

保存：

- 当前 map 位姿 `(x, y, z)`；
- header 时间戳；
- 由四元数计算的 yaw；
- 相邻位姿差分得到的低通速度估计。

速度估计公式：

```text
v_raw = (pose_now - pose_previous) / dt
v_est = 0.3 * v_raw + 0.7 * v_previous_est
```

低通的作用是减小单帧定位噪声，供 SAFE_HOLD 预测刹停位置使用。

#### `/mission/goal` → `_on_goal`

保存锁存目标。目标不会因为时间戳旧而失效，只有新消息替换。

这里同时会：

- 停止正在进行的观测扫描；
- 清除普通悬停锚点；
- 重置 APF 内部逃逸状态；
- 根据新 goal 与首锚点的距离决定 SAFE_HOLD 锚点闩锁是否仍属于同一 episode。

#### `/mission/state` → `_on_state`

保存当前任务阶段。状态变化时清理上一阶段的：

- APF 逃逸方向；
- 悬停锚点；
- 冻结航向；
- 观测扫描；
- CROSS_OBSTACLES 近邻记忆。

#### `/pointcloud/obstacles` → `_on_obstacles`

`valid=false` 时立即忽略并清空障碍内容。

`valid=true` 时把 ROS 的 `Obstacle` 转成纯 Python 的 `Obstacle`，并更新时间戳。
在 `CROSS_OBSTACLES` 阶段，若当前确实存在近邻柱，则建立短时安全记忆。

#### `/mavros/state` → `_on_mavros_state`

保存 FCU 连接状态。断连时输出零速保持，不创建任何 MAVROS 服务代理。

### 4.2 30 Hz 主循环 `_on_timer`

主循环按以下顺序执行：

```text
1. 没有位姿 → 不发布
2. 计算 dt
3. 位姿超时 → 悬停
4. 任务状态缺失/超时 → 悬停
5. SAFE_HOLD/ABORT/DONE/LAND/未知状态 → 悬停
6. FCU 断连 → 悬停
7. 无目标 → 悬停
8. 筛选障碍输入
9. ApfController.step() 计算 vx/vy/vz
10. reached?
    ├─ 是：观测扫描、到点悬停或冻结航向
    └─ 否：当前位置 + v×lead_time，再夹取边界/高度
11. 选择 yaw
12. 发布 PositionTarget
```

这条顺序非常重要：任何安全前置条件失败，都不应继续执行 APF 并发布飞行速度。

### 4.3 为什么位置 setpoint 使用 `pos + v × lead_time`

当前位姿是控制周期的起点。若只发送当前位姿，前馈速度与位置目标可能互相矛盾。
`lead_time=0.35 s` 把位置目标前移一段，使位置目标与速度指令方向一致。

它不是预测无人机真实轨迹，只是给位置控制器一个短时前视点。

### 4.4 最终输出 `PositionTarget`

发送：

- `position`：目标位置；
- `velocity`：前馈速度；
- `yaw`：机头目标；
- `yaw_rate=0`；
- `type_mask` 只忽略加速度和 yaw_rate。

坐标在 Python 中始终是 map ENU。节点不自己做 ENU→NED；MAVROS 对 map frame 的
`setpoint_raw` 消息完成转换。若节点先转换，MAVROS 会再转换一次，造成横轴和高度错误。

## 5. 源码地图

| 文件 | 主要对象 | 职责 |
| --- | --- | --- |
| `scripts/apf_core.py` | `Obstacle`、`Wall`、`Bounds` | 纯数据模型 |
| `scripts/apf_core.py` | `ApfParams` | APF 与近距安全参数 |
| `scripts/apf_core.py` | `Command` | 单步控制结果 |
| `scripts/apf_core.py` | `ApfController` | 引力、斥力、切向、逃逸、近距限速 |
| `scripts/avoidance_node.py` | `AvoidanceNode` | ROS 回调、安全门、yaw、锚点、输出 |
| `scripts/selfcheck.py` | `SelfCheck` | 仅需 roscore 的 ROS 集成自检 |
| `scripts/mock_inputs.py` | mock publisher | normal/empty/invalid/stop 输入 |
| `launch/avoidance.launch` | launch | 参数、topic、节点入口 |
| `tests/test_apf_core.py` | 纯数学测试 | 不需要 ROS |
| `tests/test_avoidance_node.py` | 节点契约测试 | ROS 桩，不启动 roscore |
| `tests/test_selfcheck.py` | 自检测试 | 判定函数、消息和 wiring |
| `tests/test_layout_regression.py` | 布局回归 | 100 个上游布局 × 5 条航线 |

## 6. APF 控制算法

### 6.1 引力

设无人机到目标的水平误差为 `(ex, ey)`，水平距离为 `d`：

```text
F_att = min(k_att * d, att_max) * (ex/d, ey/d)
```

含义：

- 距离越远，方向仍指向目标；
- 幅值最大为 `att_max`；
- 不会因为目标很远而无限加速。

### 6.2 柱子斥力

先算“机体到柱面”的表面距离：

```text
d_surface = 柱心距 - radius
```

经典 APF 斥力：

```text
F_rep = eta * (1/d_eff - 1/rho0) / d_eff²
```

其中：

- 只在 `d_surface < rho0` 时生效；
- `d_eff=max(d_surface,min_surface)` 防止除零；
- 幅值截断到 `rep_max`。

斥力方向从障碍指向无人机，也就是把机体推开。

### 6.3 GNRON：目标靠障碍时不能永远到不了

经典 APF 有一个常见问题：目标刚好在柱子或墙后时，引力和斥力可能平衡，机体停在
障碍前不再是“路障”，而是“永久终点”。

本包按目标邻近度衰减斥力：

- 柱子：`factor=min(1,(dist_agent_goal/rho0)^rep_goal_decay)`；
- 墙体：`factor=min(1,(dist_goal_wall/rho0)^rep_goal_decay)`。

`rep_goal_decay=0` 时退回经典 APF。

### 6.4 切向绕行与卡死逃逸

只有斥力时，机体会正对着柱子停住。切向力把目标方向投影到垂直斥力轴，让机体从
左侧或右侧绕过。

若 `stuck_time` 内到目标几乎没有缩短：

- 翻转切向方向；
- 切向力乘 `escape_gain`；
- 斥力乘 `escape_rep_scale`；
- 持续 `escape_time`。

### 6.5 墙体和场地边界

墙是轴对齐长方体：

- 用点到矩形距离得到到墙面距离；
- 用二维 slab 法判断“当前位置→目标”的直线是否真的穿过墙；
- 只有挡路时才加沿墙滑动力；
- 墙高以外不产生斥力。

场地边界在 `bounds_margin` 内产生向内的线性回复力，并对输出位置再做硬夹取。

## 7. 近距制动：为什么已有 APF 仍需要额外安全层

APF 斥力只决定合力方向，最终速度通常会被归一化到 `v_max`。这意味着“存在斥力”
不一定等于“速度已经足够低”。

### 7.1 真正使用的距离

```text
surface_clearance = center_distance - obstacle.radius
hull_clearance = surface_clearance - body_half_width
```

不能把柱心距误当成柱面距。`body_half_width=0.235 m` 表示机体平面碰撞半宽近似。

### 7.2 三档安全行为

| 机体包络到柱面净距 | 行为 |
| --- | --- |
| `> near_slow_surface=0.65 m` | 保留 APF 速度 |
| `0.10–0.65 m` | 把速度上限从 `v_max` 线性压到 `near_stop_speed` |
| `<= near_stop_surface=0.10 m` | 删除朝柱心速度，只保留低速切向/离开分量 |
| 柱心距 `<0.15 m` | 水平速度直接归零 |

线性限速公式：

```text
ratio = (hull_clearance - near_stop_surface)
        / (near_slow_surface - near_stop_surface)

speed_limit = near_stop_speed + (v_max - near_stop_speed) * ratio
```

示例：柱心距 `0.3 m`、柱半径 `0.1 m`：

```text
surface_clearance = 0.2 m
hull_clearance = 0.2 - 0.235 = -0.035 m
```

因此进入硬制动，不允许继续以正常 0.8 m/s 朝柱子飞。

### 7.3 为什么硬区不是简单“全停”

如果一律全停，机体可能贴在柱旁无法沿切线离开。因此：

1. 删除朝柱心的分量；
2. 保留不超过 `near_stop_speed` 的离开或切向分量；
3. 只有柱心距 `<0.15 m` 才无条件零速。

## 8. 有效空列表与短时漏检记忆

接口约定：

- `valid=false`：感知失效，`CROSS_OBSTACLES` 立即悬停。
- `valid=true, obstacles=[]`：感知正常工作，这一帧没有柱子。
- 数据超过 `obstacle_timeout`：视为输入超时，立即悬停。

单帧空列表仍可能来自近距漏检，因此增加短时记忆：

1. 只有真实看到过近邻柱子才写入记忆；
2. 记忆只在 `CROSS_OBSTACLES` 使用；
3. 后续空列表在 `near_obstacle_memory=0.35 s` 内继续使用最近近邻；
4. 记忆过期且没有新的近邻后，恢复“正常空列表照常飞”；
5. 记忆不会改写消息，也不会永久保存障碍地图。

## 9. 门/环航向策略

### 9.1 普通导航

远目标时机头朝目标方向：

```text
yaw = atan2(goal_y - pos_y, goal_x - pos_x)
```

距离目标太近时，微小位置误差会让方位角剧烈变化，因此小于
`yaw_freeze_dist=0.6 m` 时保持当前 yaw。

### 9.2 GATE_ALIGN / RING_ALIGN 冻结

进入精确对准状态时记录当前机头角。导航过程中不追目标方位角，避免转动相机视野。

### 9.3 观测点有界扫描

若只冻结机头，而门完全在相机视野外，视觉永远没有“第一帧”来锁定目标。

因此仅在以下条件同时满足时扫描：

- 状态是 `GATE_ALIGN` 或 `RING_ALIGN`；
- `cmd.reached=true`，即到达观测点；
- 位置保持不变；
- 当前 goal 没有触发“等待离开 reached”的扫描阻断。

扫描是三角轨迹：

```text
travel = rate * elapsed
period = 4 * limit
phase = travel mod period
```

偏移：

```text
phase <= limit:            offset = phase
limit < phase <= 3*limit: offset = 2*limit - phase
otherwise:                 offset = phase - period
```

默认 `±60° / 20°/s`，0.5 s 采样：

```text
0,+10,+20,+30,+40,+50,+60,+50,+40...°
```

停止条件：

- 新 goal；
- 离开 reached；
- 进入其他状态；
- SAFE_HOLD 或任何安全悬停；
- 无目标。

### 9.4 GATE_CROSS / RING_CROSS 固定通过航向

完成对准后，穿越阶段使用 `cross_yaw_states` 指定的状态，并将 yaw 固定为
`cross_yaw=0`，默认与门/环 map `+x` 轴一致。

穿越阶段不扫描。扫描只用于 ALIGN 阶段的观测搜索。

## 10. SAFE_HOLD 预测锚定与锚点闩锁

### 10.1 为什么悬停会漂

无人机进入 SAFE_HOLD 时可能仍有速度。如果当拍直接把“当前位姿”作为锚点，飞控在
惯性作用下会先冲过锚点，再被拉回。

### 10.2 预测锚定

使用位姿差分低通估计速度：

```text
v_est = 0.3 * (pose_now - pose_prev) / dt + 0.7 * v_prev
```

预测锚点：

```text
anchor = pose_now + v_est * hold_predict_time
```

默认：

- `hold_predict_time=0.3 s`；
- 水平预测偏移最大 `hold_predict_max=0.4 m`。

物理含义是估计“再刹 0.3 秒会停在哪里”，提前把目标放在停止点。

### 10.3 锚点闩锁

视觉短暂恢复后又失效，状态机可能多次进入 SAFE_HOLD。如果每次都锚当前已漂位姿，
锚点会一次比一次远，形成累积走锚。

闩锁条件：

- 已有首锚点；
- 当前 goal 距首锚点 `<= hold_latch_radius=1.0 m`；
- 当前位姿距首锚点也 `<=1.0 m`。

满足时再次使用首锚点，而不是当前漂移位置。

mission_control 在 SAFE_HOLD 和恢复时会重发 `goal=当前位姿`。#112 因此改为
“goal/pose 距首锚点在 episode 半径内就保留闩锁”，不能要求 goal 完全相等，
否则真实重发目标会每次都清空闩锁。

当新 goal 远离首锚点超过半径时，视为换门/换阶段，清除闩锁。

预测锚定和闩锁只用于 SAFE_HOLD。ABORT、DONE、LAND、位姿超时、状态缺失和 FCU
断连仍锚当前位姿，避免改变不可恢复安全状态的语义。

## 11. 参数与调参后果

### 11.1 输出与安全

| 参数 | 默认 | 调大后果 | 调小后果 |
| --- | ---: | --- | --- |
| `setpoint_rate` | 30 Hz | 更平滑、CPU 更高；最低强制 20 Hz | 低于 20 会被抬回 20 |
| `lead_time` | 0.35 s | 前视更远、更激进 | 更保守，但速度前馈匹配变弱 |
| `min_z/max_z` | 0.3/1.8 m | 扩大导航高度范围 | 更容易被高度夹取 |
| `pose_timeout` | 0.5 s | 容忍更久定位断流，风险更高 | 更快悬停 |
| `obstacle_timeout` | 0.5 s | 曾更久沿用旧障碍，风险更高 | 更频繁悬停 |
| `state_timeout` | 2.0 s | 状态丢失后保持更久 | 更快悬停 |

### 11.2 速度与 yaw

| 参数 | 默认 | 后果 |
| --- | ---: | --- |
| `v_max` | 0.8 m/s | 普通导航上限；调高需同步评估制动距离 |
| `low_v_max` | 0.3 m/s | `low_speed_states` 内上限 |
| `precise_yaw_states` | 四个门/环状态 | 状态内机头不追方位角 |
| `cross_yaw_states` | GATE_CROSS/RING_CROSS | 使用固定通过航向 |
| `cross_yaw` | 0 rad | 默认 map +x；门轴改变时要同步 |
| `yaw_freeze_dist` | 0.6 m | 近目标时冻结当前 yaw |
| `align_yaw_scan_limit_deg` | 60° | 观测搜索半幅；最大180°，0关闭 |
| `align_yaw_scan_rate_deg` | 20°/s | 搜索速度；过高会让相机运动模糊 |

### 11.3 APF

| 参数 | 默认 | 后果 |
| --- | ---: | --- |
| `k_att` | 1.0 | 引力增益 |
| `att_max` | 1.0 | 引力限幅 |
| `rho0` | 1.2 m | 斥力作用到柱面的距离 |
| `eta` | 0.5 | 斥力强度 |
| `rep_max` | 1.5 | 单障碍斥力上限 |
| `k_tan/tan_band/tan_align` | 0.6/1.0/0.15 | 切向绕行强度、范围、前向判定 |
| `rep_goal_decay` | 2.0 | GNRON 衰减；0关闭 |
| `stuck_time/stuck_eps` | 3.0/0.15 | 卡死窗口和最小进展 |
| `escape_time/gain/rep_scale` | 1.5/2.5/0.5 | 逃逸持续、切向增强、斥力弱化 |

### 11.4 近距安全

| 参数 | 默认 | 后果 |
| --- | ---: | --- |
| `body_half_width` | 0.235 m | 机体碰撞包络；调大更保守 |
| `near_slow_surface` | 0.65 m | 提前限速距离 |
| `near_stop_surface` | 0.10 m | 硬制动净距 |
| `near_stop_speed` | 0.15 m/s | 硬区切向速度 |
| `near_obstacle_memory` | 0.35 s | 单/少量漏检兜底 |

不建议为了通过某个用例盲目调整 `rho0/eta/rep_max`。先判断问题属于 APF、近距安全、
输入语义还是感知缺失。

### 11.5 SAFE_HOLD

| 参数 | 默认 | 后果 |
| --- | ---: | --- |
| `hold_predict_time` | 0.3 s | 预测制动时间；过大可能提前冲过目标 |
| `hold_predict_max` | 0.4 m | 限制预测偏移 |
| `hold_latch_radius` | 1.0 m | 判定同一 episode 的空间半径 |

这些参数目前由节点私有参数默认值提供，`avoidance.launch` 尚未全部暴露为 arg。
若要整机运行时覆盖，需要另开 planning-only 文档/参数 PR。

## 12. 已验证指标与证据

### 12.1 当前测试

| 测试 | 结果 |
| --- | --- |
| `test_apf_core.py` | 44/44 |
| `test_avoidance_node.py` | 72/72 |
| `test_selfcheck.py` | 26/26 |
| `test_layout_regression.py` | 500/500 |
| 布局柱面最小间距 | 0.327 m |
| 布局墙面最小间距 | 0.377 m |
| 布局平均耗时 | 11.8 s |

### 12.2 Noetic / VM

- PR #96 的 Linux/Noetic VM `catkin_make` 成功。
- PR #96 的规划包测试为 137 tests / 0 failures。
- PR #109 离线测试为 142 tests / 0 failures。
- PR #112 离线测试为 143 tests / 0 failures。
- 本手册对应源码在本地重新运行四套规划测试：44 + 72 + 26 + 1 = 143 个测试方法全过。
- 完整布局回归为 500/500。

### 12.3 真机/仿真证据时间线

| 基线 | 证据 | 结果边界 |
| --- | --- | --- |
| `071915c` | seed 42/7/2026 历史整机 | 三个 seed 均 DONE；最近柱几何净空 0.597/0.703/0.677 m |
| `7b10a50` | 10 seed | 8 PASS；seed2 map reset ABORT；seed6 越窗后 15 s 未恢复 ABORT |
| `0a0e2d2` | seed2026 SAFE_HOLD | 单段最大漂移 0.753→0.476 m；入场 0.8 s 过冲 0.69→0.061–0.166 m |
| `486e7ce` | seed2026 三修复叠加 | SAFE_HOLD 振荡 11→1 段；单段漂移 0.753→0.177 m；仍因门2视觉闪断 ABORT |

注意：

- 上述结果来自不同 main 版本，不能拼成“当前 main 三 seed 全部通过”。
- `071915c` 的三 seed DONE 是任务级路线通过，不能证明 #80 的真实近邻硬制动。
- `486e7ce` 的规划侧改善不改变门2视觉闪断的根因。

## 13. 当前未解决风险

### #80

- seed 42 关键近邻阶段没有 pillar_6 的 ObstacleArray。
- 部分架次的原始 Livox 在近距离没有 pillar_6 回波。
- PR #91 的硬制动代码存在，且在 pillar_4 的线性限速上真实生效；
- 但仍缺“真实 pillar_6 输出后触发 hard zone”的联合证据。
- 高净空绕开航线通过不能替代近邻专项，因此 #80 保持 open。

### #47

- 预测锚定和 episode 闩锁已显著减小 SAFE_HOLD 漂移和振荡。
- 门2仍存在视觉闪断；规划层不能凭空生成视觉证据。
- 仍需新固定 main 的三 seed 门1/门2/DONE/HOVER 验收。

### 其他限制

- `body_half_width` 是径向圆形近似，不是带航向的矩形碰撞盒。
- 近邻记忆不能覆盖数秒级感知缺失。
- PX4 对 yaw setpoint 的跟踪存在动态滞后；代码测试输出角度序列，真正角速度需 bag 验证。

## 14. 12 个可背答辩问答

### Q1：为什么规划节点是唯一 setpoint 发布者？

为了避免多个节点同时控制 PX4 产生冲突。规划节点统一处理目标、状态、位姿、障碍和
安全超时，并持续输出唯一稳定的 setpoint 流；mission_control 只负责模式、解锁和状态。

### Q2：一个控制周期发生了什么？

先检查位姿、状态、FCU、目标和障碍是否有效；再让 APF 算速度，应用低速与近距安全
限制；随后决定 continue、hover、scan 或固定 yaw；最后发布 PositionTarget。

### Q3：APF 的引力和斥力是什么？

引力指向目标并受 `att_max` 限制；斥力在柱面或墙面距离小于 `rho0` 时按
`eta*(1/d-1/rho0)/d²` 推开，并受 `rep_max` 限制。

### Q4：为什么 APF 有斥力还要近距硬制动？

APF 只给合力方向，速度最终会归一化到上限，近距时仍可能以 0.8 m/s 朝柱子飞。
近距层直接基于柱面距离和机体碰撞半宽限制速度，是独立安全兜底。

### Q5：安全距离为什么不是柱心距？

柱心距包含柱半径和机体尺寸。代码先减 `obstacle.radius`，再减
`body_half_width=0.235 m`，得到机体包络到柱面的净距。

### Q6：`valid=true, obstacles=[]` 到底怎么处理？

无近邻历史时按契约正常飞；若刚出现过近邻且在 0.35 s 记忆内，则继续使用最近近邻；
记忆过期且无新近邻后恢复正常空列表语义。`valid=false` 或超时始终立即悬停。

### Q7：为什么门环观测时要扫描？

机头冻结虽然防止相机视野被带跑，但门若完全在视野外，视觉无法产生第一帧。
在 ALIGN 观测点 reached 后做有界左右扫描，用物理视野帮助视觉首次捕获。

### Q8：扫描会不会影响穿越？

不会。扫描只在 GATE_ALIGN/RING_ALIGN 的 reached 观测点启用；一离开 reached、进入
GATE_CROSS/RING_CROSS、goal 改变或 SAFE_HOLD 就停止。穿越使用固定 `cross_yaw`。

### Q9：为什么新 goal 到达后扫描不能立刻重启？

mission_control 会在状态变化时重发 goal。如果仍位于 reached 容差内就立刻重启，
会继承旧扫描相位或造成反复开关。因此必须先离开 reached，再允许新扫描。

### Q10：SAFE_HOLD 为什么用预测锚点？

无人机入场带速，直接把当前位置当锚点会先冲过头。用 pose 差分估计速度，并把锚点
前移到 `pose+v*0.3s`，可抵消入场动量。

### Q11：锚点闩锁解决什么问题？

GATE_CROSS↔SAFE_HOLD 振荡时，每次重入若重新锚当前漂移位姿，锚点会越来越远。
同 episode 内复用首锚点可阻止累积走锚；goal/pose 离首锚超过 1 m 才清闩锁。

### Q12：为什么三 seed 通过仍不能关闭 #80？

三 seed happy path 可能通过高飞或绕开近柱，没有验证“近邻 raw Livox 被点云输出并
触发规划硬制动”。#80 需要专门的可见近邻回波和真实 setpoint 降速证据。

## 15. 五分钟答辩讲稿

### 0:00–0:40 模块定位

“大家好，我负责 planning_avoidance，也就是整机唯一的控制 setpoint 发布者。
mission_control 告诉我们目标和任务阶段，点云告诉我们障碍，MAVROS 提供位姿。我的节点
把这几类信息统一成一条 30 Hz 的 PositionTarget 流，避免多个节点争抢控制权。”

### 0:40–1:30 数据流

“每个周期先检查位姿、状态、FCU、目标和障碍是否有效。任何安全输入失效就先悬停。
有效时，APF 根据目标引力、柱墙斥力、切向和边界力算速度，再应用低速和近距安全限制。
如果已经到目标，就根据任务阶段悬停或扫描；否则用速度和 lead time 生成前视位置目标。”

### 1:30–2:30 APF 与改进

“经典 APF 的斥力是 eta*(1/d-1/rho0)/d²。但目标靠墙时会产生伪平衡，所以加入
GNRON 衰减；柱子会让引力斥力共线，所以加入切向绕行和卡死逃逸。墙则用线段穿盒检测
和沿墙滑动力。所有力最终仍受速度上限和边界约束。”

### 2:30–3:20 近距安全与漏检

“seed42 暴露的是有斥力但仍以 0.8 m/s 前进。我们把柱心距减柱半径和机体半宽得到
真实净距，分三档执行线性限速、朝柱分量删除和零速。短时有效空列表只在近邻记忆
0.35 s 内沿用最近柱；过期后仍按接口正常飞行，不改变消息语义。”

### 3:20–4:10 门搜索和 SAFE_HOLD

“门在视野外时，ALIGN 观测点会围绕冻结航向做 ±60 度、20 度每秒的有界扫描；
GATE_CROSS 永远不扫描。SAFE_HOLD 则用速度估计预测刹车锚点，并用首锚点闩锁抑制
反复重入造成的累积走漂。”

### 4:10–5:00 验证与诚实边界

“当前有 143 个规划测试、500 条布局线路通过。真实链路里线性限速已经触发。
但 #80 的 pillar_6 近邻原始回波仍会缺失，所以不能宣称近距硬制动已完成真实闭环；
#47 也需要新三 seed 的门搜索、SAFE_HOLD 和 DONE 证据。我们保留了这些风险，
不会把高净空 happy path 当成专项通过。”

## 16. 代码演示路径

### 演示 1：启动参数

打开 `launch/avoidance.launch`，指出：

- 30 Hz setpoint；
- GATE_CROSS/RING_CROSS 低速；
- `precise_yaw_states`、`cross_yaw_states`；
- ±60°/20°/s 扫描；
- 近距三档参数。

### 演示 2：主循环

打开 `scripts/avoidance_node.py`，搜索：

```text
def _on_timer
```

按顺序讲：

```text
pose timeout
→ state/FCU/goal
→ _usable_obstacles
→ _ctrl.step
→ reached/scan/hover
→ _publish
```

### 演示 3：近距安全

在 `scripts/apf_core.py` 搜索：

```text
def _limit_near_pillar
```

展示：

```text
surface = center_distance - radius
hull_clearance = surface - body_half_width
```

再指出线性限速和朝柱分量删除。

### 演示 4：漏检记忆

在 `avoidance_node.py` 搜索：

```text
def _usable_obstacles
def _remember_near_obstacles
def _recent_near_obstacles
```

强调“只在 CROSS_OBSTACLES、只在近邻后、只保留短时”。

### 演示 5：yaw

搜索：

```text
def _nav_yaw
def _observation_scan_offset
def _publish_observation_scan
```

说明 precise freeze、cross yaw、reached scan 和停止条件。

### 演示 6：SAFE_HOLD

搜索：

```text
def _publish_hover
```

指出：

- `_vel` 来自 pose 差分低通；
- 预测锚点；
- episode 半径闩锁；
- 只有 SAFE_HOLD 使用预测，其他保持态不改变。

### 演示 7：测试

```bash
python3 src/planning_avoidance/tests/test_apf_core.py
python3 src/planning_avoidance/tests/test_avoidance_node.py
python3 src/planning_avoidance/tests/test_selfcheck.py
python3 src/planning_avoidance/tests/test_layout_regression.py
```

在 `test_avoidance_node.py` 搜索：

```text
class TestObservationYawScan
class TestPredictiveHoldAnchor
class TestIssue80NearRangeSafety
```

模块化讲测试比逐行念代码更适合答辩。

## 17. 演示时不要犯的错误

- 不要把 `PositionTarget` 说成已执行的无人机状态，它是控制目标。
- 不要在 map 坐标系外讲本节点的障碍中心。
- 不要把路径扫描角度当成真实机头角度，真实响应要由位姿回放确认。
- 不要把 `valid=true, []` 一律说成异常，它也可能是正常无柱结果。
- 不要声称预测锚点适用于所有保持态，它只用于 SAFE_HOLD。
- 不要用三 seed happy path 替代 #80 的硬制动专项。
- 不要为了让一个 seed 通过而随意改 `rho0/eta/rep_max`。
