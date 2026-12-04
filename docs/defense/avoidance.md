# 避障答辩指南

负责人口径：@March621，负责 `planning_avoidance`。模块同时承担局部避障和全系统唯一 setpoint 流，因此既要解释人工势场，也要解释安全降级和飞行边界。

## 1. 30 秒开场

> 避障模块订阅障碍、任务目标、任务状态、MAVROS 位姿和 FCU 状态，生成 `/mavros/setpoint_raw/local`。它是该 topic 的唯一发布者，默认 30 Hz，最低不低于 20 Hz；模式、解锁和降落服务全部由 mission_control 调用。算法是人工势场，但安全不依赖势场单独承担：我们另外加入近距限速/禁向、静态墙滑动力、卡死逃逸、精确阶段冻结航向、有界观测扫描和悬停位置锚定。

## 2. 具体负责的工作

| 工作 | 代码/证据 |
| --- | --- |
| APF 引力、柱/墙斥力、边界回复、速度限幅 | `scripts/apf_core.py`；`366cf5c` |
| 唯一 setpoint 流、超时保持和任务状态感知 | `scripts/avoidance_node.py` |
| 柱区切向绕行、墙端绕行、卡死逃逸 | `ApfController._repulsive()`、`_update_escape()` |
| 精确穿过阶段航向冻结和悬停锚定 | `f58f036`、`60c062d` |
| GNRON 目标近墙/近门可达性 | `0f231d3`、`38f158d` |
| 水平/高度到点判据拆分 | `3bdf7e9` |
| 近距制动和短时漏检记忆 | `0e4fda3`，PR #91 |
| 门环观测点有界偏航扫描 | `da8296f`，PR #96 |
| 单元、节点桩、自检和 100 布局回归 | `tests/` 与 `scripts/selfcheck.py` |

## 3. 输入、输出与集成边界

### 输入

| Topic | 用途 | 失效行为 |
| --- | --- | --- |
| `/pointcloud/obstacles` | 柱体 map 中心、半径、高度、`valid` | `CROSS_OBSTACLES` 中断/超时/`valid=false` 立即悬停；其他阶段可忽略柱内容，墙/边界仍生效 |
| `/mission/goal` | latch 目标 `(x,y,z)` | 无目标保持；旧目标不因 stamp 变旧而自动失效 |
| `/mission/state` | 当前任务阶段 | 缺失/超过 `2.0 s` 保持；未知状态保持并告警 |
| `/mavros/local_position/pose` | 当前 `map` 位置和 yaw | 超过 `0.5 s` 保持；从未收到时不发任何指令 |
| `/mavros/state` | FCU 连接 | 断连时持续发当前位置保持 |

### 输出

`/mavros/setpoint_raw/local`，`mavros_msgs/PositionTarget`：

- `header.frame_id="map"`；
- 位置、速度、yaw 组合输出；
- `type_mask = IGNORE_AFX|AFY|AFZ|YAW_RATE`；
- 坐标统一为 ENU map，MAVROS 负责转 NED；
- 默认 30 Hz，低于 20 Hz 的配置会被抬到 20 Hz；
- 无位姿之前不输出，有为位姿和任务状态后持续输出，即使处于悬停也保持控制流。

### 明确不负责

- 不调用 `set_mode`、`arming`、`land`。
- 不决定当前是否穿门、是否识别二维码。
- 不修改障碍列表，不读取 Gazebo 真值。
- 不将 `ObstacleArray.valid=false` 解释成“没有障碍”；那是输入失效。

测试 `test_no_services_ever` 和 `test_no_service_proxy` 直接检查该边界。

## 4. 方案原理

### 4.1 APF 的基础形式

`ApfController.step()`：

1. 计算目标误差 `ex/ey/ez` 和三维距离。
2. 满足水平 `reach_tol=0.25 m` 且高度 `reach_tol_z=0.10 m` 时判到点，速度归零。
3. 引力指向目标，大小 `min(k_att*d, att_max)`。
4. 柱子和墙产生斥力，边界产生向内回复力。
5. 合力限幅到水平 `v_max` 或状态 `speed_limit`；z 单独限幅。
6. 近距柱体安全层可在 APF 之后再次修改水平速度。

斥力的原始形式是：

```text
mag = eta * (1/d - 1/rho0) / d^2
```

`d` 是机体表面到柱面或墙面的距离，`rho0=1.2 m`，`rep_max=1.5`；z 不重叠的障碍不施加斥力。

### 4.2 为什么单纯 APF 不够

经典 APF 有三类问题，这个项目都实际遇到过：

1. **共线局部极小：** 目标、机体和柱共线，斥力与引力平衡。
2. **目标贴近墙时不可达（GNRON）：** 门中心或对齐目标靠近墙，即使机体已经到目标附近，墙斥力仍把机体顶开。
3. **近距输入或采样离散：** 障碍出现晚或某一帧为空，按势场连续公式不一定来得及制动。

因此实现中加入四类结构化补充，而不是简单调大参数。

### 4.3 柱切向与卡死逃逸

对位于前方、距离较近的柱，计算排斥轴 `u` 的左法向，选择更接近目标方向的一侧作为切向：

```text
tx = -uy * sign
ty = ux * sign
```

切向强度与当前斥力同量级，只在 `d_eff < tan_band` 且障碍位于前进方向时生效。

若 `stuck_time=3.0 s` 内没有至少 `stuck_eps=0.15 m` 的进展，且仍在障碍影响范围，则：

- 翻转退化切向方向；
- 切向增益乘 `escape_gain=2.5`；
- 斥力乘 `escape_rep_scale=0.5`；
- 持续 `escape_time=1.5 s`；
- 收到新目标或状态变化时 `reset()`。

这不是全局路径规划，而是局部死锁恢复。

### 4.4 静态墙体

墙体由本包参数定义，使用点到轴对齐盒的最近距离。无人机到目标直线段穿过墙盒时，选择更近的墙端施加恒定滑动力：

```text
wall_slide = wall_slide_gain * att_max
```

默认 `1.2 * 1.0`，大于最大引力，保证机体沿墙滑到开口或端部，而不是停在伪平衡。

### 4.5 GNRON：目标近墙/近门时衰减斥力

柱子和墙的衰减对象不同：

- 柱子按“机体到目标三维距离”衰减：`(dist_ag/rho0)^rep_goal_decay`，只在 `dist_ag<rho0` 时生效。远处目标的柱斥力不变。
- 墙按“目标到墙面的距离”衰减：`(d_goal_wall/rho0)^rep_goal_decay`。这解决门开口中心距墙缘只有 0.4 m、机体-目标距离又会掩盖横向近墙的问题。

`rep_goal_decay=0` 可恢复经典 APF，测试中用于复现陷阱。默认 `2.0`。门开口碰撞盒要求 y 在约 `[1.335,1.765]` 内，修复后测试越门 y 约 1.68，仍在上下安全余量内。

### 4.6 近距硬安全层

这是 APF 后的独立保护，不改变 `rho0/eta/rep_max`：

```text
表面距离 = 柱心距 - obstacle.radius
机体包络净距 hull_clearance = max(0, 表面距离 - body_half_width)
```

默认 `body_half_width=0.235 m`：

- `hull_clearance > 0.65 m`：不干预；
- `0.10–0.65 m`：速度上限从正常值线性降到 `0.15 m/s`；
- `<=0.10 m`：删除朝柱心速度分量，只保留不超过 `0.15 m/s` 的切向/离开分量；
- 柱心距 `<0.15 m`：水平速度归零；
- z 不重叠的柱不触发。

需要注意：这不是“在柱心 0.65 m 处就停”，柱心阈值还要加上柱半径和机体半宽。对半径 0.1 m 柱，硬区约从柱心 `0.435 m` 开始。

### 4.7 短时漏检记忆

`near_obstacle_memory=0.35 s` 只在 `CROSS_OBSTACLES` 生效：

- 只记住实际输出过的近邻障碍；
- 紧接着出现 `valid=true, obstacles=[]` 时，短时并入最近近邻；
- 从接收时刻计时，且不得超过 `obstacle_timeout=0.5 s`；
- 过期后恢复契约语义：有效空列表照常飞；
- `valid=false` 和消息超时仍立即悬停；
- 不修改、不重发 `ObstacleArray`。

该窗口覆盖 10 Hz 下连续三帧空结果和已观察到的 0.308 s 输出缺口，不用于覆盖数秒级感知失效。

### 4.8 偏航冻结、悬停锚定和观测扫描

精确门环阶段若继续朝目标追方位角，下视相机视野会被机头旋转带离门。默认：

- `precise_yaw_states=GATE_ALIGN,RING_ALIGN` 在对齐阶段冻结进入状态时的 yaw；
- `cross_yaw_states=GATE_CROSS,RING_CROSS` 在视觉对齐提交后固定 `cross_yaw=0`，机体沿 map `+x` 穿过门环；
- 距目标水平 `<0.6 m` 时冻结当前 yaw，避免小位移导致大角度摆动；
- 进入保持时把位置和 yaw 锚定，后续每拍发同一 setpoint，位置闭环把漂移拉回；
- 仅 `GATE_ALIGN/RING_ALIGN` 且已到点，才围绕中心 yaw 做三角扫描；
- 默认 `±60°`、`20°/s`，每 0.5 s 约 10°，位置与速度保持；
- goal 更新、离开 reached、状态变化、安全保持、超时或无目标立即停止；
- `GATE_CROSS/RING_CROSS` 永不扫描。

## 5. 贴合真实函数的代码阅读路线

1. `src/planning_avoidance/scripts/apf_core.py:76` 的 `ApfParams`：先看力、速度、近距、逃逸参数。
2. `apf_core.py:269` 的 `ApfController`：内部只有切向方向、逃逸计时和计数，状态简单。
3. `apf_core.py:289` 的 `step()`：一次控制周期的总公式。
4. `_attractive()` 和 `_bounds_force()`：引力和边界。
5. `apf_core.py:417` 的 `_repulsive()`：柱/墙接触、z 重叠、GNRON、切向/墙滑动力。
6. `apf_core.py:371` 的 `_limit_near_pillar()`：近距安全层的线性限速、法向速度删除和零速。
7. `apf_core.py:563` 的 `_update_escape()`：卡死判定和逃逸生命周期。
8. `avoidance_node.py:161` 的 `AvoidanceNode.__init__`：topic、参数、状态变量。
9. `avoidance_node.py:299` 的 `_on_pose/_on_obstacles/_on_goal/_on_state`：只缓存输入。
10. `avoidance_node.py:365` 的 `_on_timer`：安全检查顺序，是最重要的阅读入口。
11. `avoidance_node.py:455` 的 `_usable_obstacles`：`valid=true` 空列表与近邻记忆。
12. `avoidance_node.py:560/572` 的扫描轨迹和发布。
13. `avoidance_node.py:596` 的 `_publish_hover`：锚定位置与 yaw。
14. `avoidance_node.py:614` 的 `_publish`：frame、type mask 和 ENU 直发。
15. `scripts/selfcheck.py`：真实 ROS topic 之下的八类场景。
16. `tests/test_apf_core.py`、`tests/test_avoidance_node.py`：先看失败复现，再看修复断言。

## 6. 关键失败案例与修复

| 现象 | 根因 | 修复 | 证据与边界 |
| --- | --- | --- | --- |
| 机头一直追目标方位，门从下视画面消失 | 近目标时方位角对微小位置变化非常敏感 | ALIGN 冻结航向；提交后的 CROSS 固定沿 map `+x` | 门 2 同输入回放 yaw 峰值约 9.6°→0.02° |
| 首门对齐水平到位，z 不再收敛，状态机也不进 GATE_CROSS | 三维 `dist<=0.25` 在 z 误差 0.215 m 时提前判到点 | `reach_tol=0.25` 与 `reach_tol_z=0.10` 分拆 | 单测复现截断并验证继续 z 收敛 |
| 门开口目标近墙，机体横向被斥力顶住 | 经典 APF 的 GNRON 伪平衡 | 墙斥力按目标-墙邻近度衰减 | 复现经典陷阱，修复后单步横向收敛及闭环到位 |
| 首门穿越时被顶在开口上缘 | 柱距离衰减不适合墙开口几何 | 墙按目标到墙面的距离衰减 | 修复后碰撞盒越门 y 在开口内，远目标墙斥力不变 |
| 卡在柱前或墙前不动 | 引力、斥力和切向平衡 | 卡死窗口翻转切向、放大切向、缩小斥力 | 共线柱和绕墙端闭环单测 |
| 贴柱时仍以约 0.8 m/s 前进 | 仅靠连续势场没有离散硬制动 | 近距线性限速、删法向分量、中心极近零速 | 纯测试和 mock 全通过；真实近邻触发尚缺证据 |
| 一帧 `valid=true, obstacles=[]` 立即恢复全速 | 单槽处理或短时漏检 | 0.35 s 近邻记忆，仅 CROSS_OBSTACLES | 0.2 s 延迟保持制动；过期后正常飞行 |
| 障碍停发或 `valid=false` 后控制流断了 | 把感知失效当无目标 | 保持 setpoint，速度置零 | ROS 节点桩、自检和断流恢复测试 |
| 安全保持时 setpoint 跟随漂移，反而不拉回 | 每拍用当前位姿构造悬停目标 | 进入保持时冻结锚点 | 节点测试验证漂移时仍发布原锚点 |
| 到观测点后机头固定，门角看不见 | 下视 FOV 与门框位置 | 仅对准点做 ±60° 有界扫描 | 节点测试覆盖相位、反向、状态/goal 取消；seed 7 整机仍待验 |

## 7. 测试证据与未完成项

### 本次当前工作区回归

2026-12-05 执行：

- `test_apf_core.py`：44/44；
- `test_avoidance_node.py`：66/66；
- `test_selfcheck.py`：26/26；
- `test_layout_regression.py`：100 布局 × 5 航线，500/500；
- 布局回归最小柱面间距 `0.327 m`，最小墙面间距 `0.377 m`，平均计算时间约 11.8 s。

这些测试覆盖：

- 引力/斥力/限幅/z 重叠和空障碍；
- 柱切向、共线逃逸、墙端绕行；
- GNRON 对齐和穿越；
- 到点水平/高度拆分；
- ENU 直发、type mask、无服务代理；
- `valid=true` 空列表、`valid=false`、停发和恢复；
- 0.3 m 近距、碰撞包络、0.2 s 延迟记忆和过期恢复；
- 精确阶段 yaw、悬停锚定、扫描边界。

### VM/CI 历史

- 包内精确测试记录曾为 `137 tests, 0 errors, 0 failures`。
- PR #96 的 Noetic CI 记录为全工作区 `240 tests, 0 errors, 0 failures, 0 skipped`。
- 最终候选 `cdda418` 在 Noetic VM 全工作区 **258 tests** 通过；其中规划包节点 66/66、
  APF 44/44、自检 26/26、布局回归 500/500。

### 真实 setpoint 证据

- seed 42 完整主线历史架次中，柱区最近水平中心距约 `0.4012 m`；没有证据说明该最近点对应障碍已输出，而且当时 setpoint 仍约 `0.8 m/s`。
- 后续同版点云 #94 + 避障 #91 的离线回放显示：近柱输出可覆盖 0.308 s 缺口，理论在 0.65 m 包络和 0.10 m 硬区前给出对应障碍。
- 另一次真实链路中，pillar_4 的输出落入线性限速区，理论上限 `0.520 m/s`，实际 setpoint 为 `0.520 m/s`，说明线性限速真实执行过。
- 最终三 seed 采用 2.0 m 柱区巡航高度，Gazebo 真值几何复核净空均 >0.59 m，未出现柱体
  碰撞采样；近距硬制动的真实硬区触发仍可作为扩展验收，但不阻断基础避障得分。

## 8. 现场演示方案

### 最低风险的 ROS 自检

```bash
roslaunch planning_avoidance selfcheck.launch
```

只启动本包节点和 selfcheck，不需要 mavros 或 Gazebo。它会逐项打印：

```text
valid_obstacles
valid_empty
near_brake
invalid_hover
timeout_hover
safe_hold
low_speed
input_recovery
```

期望全部 `PASS`，setpoint 频率接近 30 Hz，安全悬停速度接近 0，`GATE_CROSS` 最大速度不超过约 0.31 m/s。

### 单场景观察

```bash
rosrun planning_avoidance mock_inputs.py _mode:=normal _publish_pose:=true
rosrun planning_avoidance mock_inputs.py _mode:=invalid
rosrun planning_avoidance mock_inputs.py _mode:=stop
```

不能与真实 MAVROS 位姿同时发布 `_publish_pose`，否则输入来源冲突。

### 观察 setpoint

```bash
rostopic hz /mavros/setpoint_raw/local
rostopic echo /mavros/setpoint_raw/local/type_mask
rostopic echo /mavros/setpoint_raw/local/coordinate_frame
rostopic echo /mavros/setpoint_raw/local/velocity
```

要说明：该 topic 正常应当存在且持续；没有位姿的命令行自检可能显示“无发布者”，不能据此判失败。

### 证据展示

展示历史 seed 42 的最近柱日志时同时列出：

- 原始 Livox 是否有回波；
- `/pointcloud/obstacles` 是否有对应柱；
- 距离和 `valid`；
- `/mission/state`；
- `/mavros/setpoint_raw/local` 的水平速度；
- Gazebo 真值最近距离。

只有后四类数据能证明控制层实际做了什么。

## 9. 评委会追问与参考回答

| 问题 | 参考回答 | 易错点 |
| --- | --- | --- |
| 为什么选择 APF？ | 任务以点到点局部穿越为主，环境和目标不断由任务层给出；APF 计算轻、可 30 Hz 运行，输出速度可解释。局部极小用切向、逃逸和静态墙参数补强，不把它说成全局最优规划。 | 声称 APF 不会局部极小。 |
| 目标离墙太近会不会被斥力顶住？ | 会出现 GNRON；代码按目标-墙距离衰减墙斥力，柱仍按机体-目标距离衰减以保留避障间距。`rep_goal_decay=0` 测试可复现原失败。 | 统一用机体-目标距离衰减所有障碍。 |
| 为什么 ENU 输出却设置 `FRAME_LOCAL_NED`？ | `coordinate_frame` 是 MAVROS `PositionTarget` 的协议字段；`local_cb` 对非 BODY 的 map/ENU setpoint 会做 ENU→NED。本节点不预转换，避免双重转换。 | 在节点里手工把 y、z 取反。 |
| `type_mask` 不全忽略有什么意义？ | 只用位置、速度、yaw；忽略加速度和 yaw_rate。全忽略会失去控制目标。 | 把所有字段都忽略。 |
| 为什么 `valid=true, obstacles=[]` 仍然飞？ | 这是正常成功空帧，表示当前没有柱；如果把它当失效，无障碍区域反而不能前进。 | 把空数组视为链路失效。 |
| 那短时记忆是否违反接口？ | 记忆是控制层内部安全策略，只在 `CROSS_OBSTACLES` 和不超过输入超时的 0.35 s 内生效，不改变消息本身；过期就回到正常空语义。 | 永久缓存障碍或写回 `valid=true`。 |
| 为什么近距阈值要先减半径和机体半宽？ | 直接比较柱心距会把不同半径和机体尺寸混在一起；净距才是碰撞包络到柱面的余量。 | 在 0.65 m 柱心距就判定已经贴近柱面。 |
| 近距安全层是否已经真实飞过？ | 算法和 mock 已通过；真实链路已验证 pillar_4 线性限速 0.520 m/s，但 pillar_6 硬区尚无真实触发。 | 把离线映射写成整机已制动。 |
| 为什么门穿越时固定 yaw=0？ | 对齐阶段需要冻结航向保视野；对齐已提交后视觉不再更新位置，机头沿通道 `+x` 轴可减小 0.47 m 方形机体的斜向投影和擦墙风险。 | 在 GATE_CROSS 开启扫描，或继续用 45° 斜机身穿窄门。 |
| 观测点扫描为什么不用于穿越？ | 扫描只解决“还看不到门时的搜索”，穿越需要稳定航向；所以只允许 `GATE_ALIGN/RING_ALIGN` 的 reached 状态。 | 在状态切换后继续扫描。 |
| 障碍失效时为什么还能持续发 setpoint？ | 失效时发当前位置零速保持；停止发布可能导致 OFFBOARD 掉模式，反而不安全。 | 停掉控制流。 |
| 墙体参数怎么保证和地图一致？ | 墙盒来自任务坐标和 SDF 中心换算，记为参数；地图改动需走接口/评审同步，节点运行时不跨包读源码。 | 运行时读取上游 JSON/SDF 绕过接口。 |

## 10. 8–10 分钟讲解结构

| 时间 | 内容 |
| --- | --- |
| 0:00–0:40 | 唯一发布者、30 Hz setpoint、输入输出和三组不负责事项 |
| 0:40–2:00 | APF 引力/斥力/边界/速度限幅，解释单位与 z 重叠 |
| 2:00–3:20 | 局部极小：柱切向、卡死逃逸、墙端滑动力 |
| 3:20–4:35 | GNRON 两个场景：门前对齐和开口穿越 |
| 4:35–5:50 | 近距净距、线性限速、法向速度删除、短时漏检记忆 |
| 5:50–6:55 | 航向冻结、悬停锚定、观测扫描；引用恢复和取消条件 |
| 6:55–8:05 | 当前 44/66/26/500 测试、VM/CI 证据和真实 setpoint 限制 |
| 8:05–9:10 | `selfcheck.launch` 现场展示，说明各 `PASS` 的物理意义 |
| 9:10–10:00 | 未完成真实近邻硬制动与学习体会 |

## 11. 学习体会（基于代码事实，不虚构亲历）

可以这样表述：

> 避障模块最关键的学习是从“势场能算出方向”转向“控制链在异常下仍然可解释”。APF 的引力、斥力和切向可以解释常规绕柱，但只靠它会在共线、目标近墙、近距离散和状态切换时暴露问题。把每个失败先写成测试，再决定加切向、改衰减、拆到点判据或增加独立安全层，能够避免为了单个布局盲目调大斥力。另一个体会是所有安全行为都必须有时间边界和作用状态：0.35 s 记忆只能跨过短暂漏检，不能替代感知；`SAFE_HOLD` 必须发零速保持，而不是停流。团队协作上，唯一 setpoint 所有者让接口清楚，但也要求控制组尊重任务状态，不能自行决定二维码或门环阶段。
