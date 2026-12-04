# 集成答辩指南

负责人口径：集成负责人 @HZ7-cat。这里的“集成”不是把所有代码归自己写，而是维护任务主线、接口接线和最终证据。

## 1. 30 秒开场

> 我负责把点云、视觉、避障和飞控串成一条可判定、可恢复的任务链。`mission_state_machine.py` 只做任务决策，`mission_node.py` 只做 ROS 翻译；状态变化后发布目标和状态，避障是唯一 setpoint 发布者，模式、解锁和降落服务由我方调用。我们不以“脚本都启动了”作为集成成功，而以同一 seed 下状态、感知、setpoint 和落点真值能否对应起来作为证据。

## 2. 具体负责的工作

可从 git 历史和代码中核对的集成工作包括：

| 工作 | 证据 |
| --- | --- |
| 建立任务拆解、接口契约、seed 复现和公共数据基线 | `docs/task-breakdown.md`、`docs/interfaces.md`、`docs/m2-baseline.md`；`a21fad7` 接通 seed |
| 实现 ROS 无关的状态机与 ROS 适配层 | `mission_state_machine.py`、`mission_node.py`；最小状态机与接线 commit `60e259f` |
| 接入真实视觉、点云、避障节点 | `bringup.launch` include 四包；联调记录见 `src/mission_control/docs/validation.md` |
| 处理首门观测、第二门交接、QR 与图片误标 | `be9d883`、`33a6209`、`4bee9ef`、`f9eee83`、`cb197bd` 等 |
| 组织 seed 42 整机复飞并记录证据 | `aecc06f`、`e4e2d86`；`validation.md` 的 live_gazebo 记录 |
| 明确未完成项，防止用真值或历史位姿掩盖失败 | 状态机静态边界测试、`RETURN_CORRIDOR` 默认拒绝、失效即 `SAFE_HOLD` |

集成负责人还维护地图包和启动入口，但答辩时应把“上游地图随机生成”和“本组任务逻辑”分开说，不能把任务书或上游代码写成自己原创。

## 3. 输入、输出与集成边界

### 输入

- `/mavros/local_position/pose`：`map` 系位姿，超时 `0.5 s`。
- `/mavros/state`：飞控连接、模式、解锁状态，接收时间超时 `1.0 s`。
- `/mavros/setpoint_raw/target_local`：确认 OFFBOARD 前避障已有稳定输出，且飞行中 setpoint 反馈仍新鲜。
- `/pointcloud/obstacles`：柱区障碍有效性；`CROSS_OBSTACLES` 中超时或 `valid=false` 立即 `SAFE_HOLD`。
- `/vision/passage_targets`：当前门/环类型、编号、可见性、中心位姿，超时 `0.6 s`。
- `/vision/recognitions`：`qr:<类别>` 和 `pad:<类别>`，QR/PAD 阶段超时进入安全流程。

### 输出

- `/mission/goal`：`geometry_msgs/PoseStamped`，`map` 系，latch。
- `/mission/state`：`std_msgs/String`，变化立即发、约 1 Hz 重复，latch。
- MAVROS 服务：`/mavros/set_mode`、`/mavros/cmd/arming`、`/mavros/cmd/land`。

### 明确不负责

- 不发布 `/mavros/setpoint_raw/local`。
- 不订阅 Gazebo 真值或 `/mission/qr_text`。
- 不自行识别目标，也不直接修改障碍列表。
- 不用 `visible=false` 的历史位姿开始/恢复对齐；只有完整对齐后的单次有界 `CROSS` 可沿用锁存中心。
- 不用 wall time 代替 ROS time。

这条边界在 `RosBoundaryTest.test_production_publishers_and_forbidden_interfaces` 中被静态检查，答辩时可以直接指出测试名。

## 4. 方案原理

### 4.1 纯逻辑层与 ROS 层分离

`mission_state_machine.py` 不导入 `rospy`。它接收 `PoseSample`、`FlightStateSample`、`ObstacleBatch`、`PassageBatch`、`RecognitionBatch`，输出 `Goal`、状态变化和 `ServiceRequest`。因此 45 项任务状态测试可以在没有 ROS 的机器上运行。

`mission_node.py` 是薄适配层：

1. 把 ROS 消息转成 dataclass。
2. 在每个定时 tick 调用 `machine.update(now)`。
3. 状态或目标版本变化时发布。
4. 取出服务请求并调用 MAVROS，再把成功或失败回填状态机。

这种拆分的价值是：任务逻辑可以在 ROS 不稳定、Gazebo 未启动甚至 Windows 上复现；ROS 层只承担消息编解码和服务调用。

### 4.2 单入口状态迁移

所有正常状态切换都经过 `_transition()`。它除了改 `state`，还负责：

- 记录 `state_since` 和 `state_version`；
- 给新状态设置初始目标；
- 进入 `SAFE_HOLD` 时记录中断状态和原因；
- 进入 `ABORT` 时记录不可恢复原因并尝试降落；
- 清空或保留门观测连续计数。

答辩时不要只说“有一个状态机”，要能说明所有状态切换集中到一个出口，避免多个 handler 各自改状态导致版本和日志不一致。

### 4.3 主状态序列

| 状态 | 决策 |
| --- | --- |
| `INIT` | 等待 FCU、`map` 位姿和连续 1 s setpoint 反馈；请求并确认 OFFBOARD |
| `TAKEOFF` | 解锁，目标 `(0,0,1.2)` |
| `HOVER_3S` | 在 XY/Z 容差内累计 3 s |
| `CROSS_OBSTACLES` | 要求障碍输入新鲜且有效，先在 `x=0.5` 爬升到 2.0 m，再到 map `x=6.5` |
| `GATE_ALIGN` | 当前门未入画时依次检查中心/左/右三条门道；可见且稳定后到门前 0.8 m |
| `GATE_CROSS` | 沿对齐时锁存的中心到门外 0.8 m；近平面失锁不更新位置 |
| `QR_INSPECT` | 在 `(13,0,1.2)` 要求同一 QR 标签连续 3 个不同图像周期 |
| `PAD_SEARCH` | 依次搜索 `(15,2)`、`(15,0)`、`(15,-2)`，只接受 `pad:<QR类别>` |
| `PAD_APPROACH` | 对准图片中心，进入 `LAND` 前再次确认新鲜匹配 |
| `LAND` | 调用 land 服务，在低高度持续稳定后进入 `DONE` |
| `SAFE_HOLD` | 撤下前进目标，修复输入后回顾中断状态；5 s 不恢复则 `ABORT` |
| `ABORT` | 终止任务，可降落时调用 land |

`RETURN_CORRIDOR` 在枚举中存在，但 `MissionConfig.validate()` 会拒绝 `return_corridor_enabled=true`，因此不能把“枚举存在”说成“双项流程已实现”。

### 4.4 门观测的核心逻辑

真实相机在柱区出口可能还看不到门，所以首门不是一进 `GATE_ALIGN` 就要求精确门中心：

1. 视觉流有效但当前门未跟踪时，飞到首门观测区域 `x=8.05 m`。
2. 以任务书 1 m 门道间距依次检查 `y=2.50`、`1.50`、`3.50 m`；每点给 6 s 原地偏航扫描。
3. 必须完整 XYZ 到当前搜索点；六个几何航点都无目标才 `SAFE_HOLD`。
4. 获得当前门连续 3 个不同图像时间戳的 `visible=true` 后锁存中心和高度，移动到门前 0.8 m；
   此后视觉 `visible=false` 不更新位置，但视觉流仍须有效；离横向/高度窗口时先停止前进并回中，
   5 秒仍无法恢复才安全悬停。
5. 穿越阶段失锁则撤下目标；`SAFE_HOLD` 中只有本机已经越过门中心、横向和高度误差合格、输入仍新鲜时，才允许确认“已越门”并交接。

第二门使用独立的观测点 `(10.48, 2.50, 2.28)` 和同样的事件逻辑。首门与第二门都完成才进入 `QR_INSPECT`。

## 5. 贴合真实函数的代码阅读路线

建议严格按以下顺序，不要先陷入全部参数：

1. `src/mission_control/scripts/mission_state_machine.py:14` 的 `States`：确认 16 个合法字符串。
2. `mission_state_machine.py:84` 的 `MissionConfig`：理解超时、容差、观测点、`passage_mode`。
3. `mission_state_machine.py:386` 的 `update()`：每个 tick 的唯一入口。
4. `_begin_tick()`、`_check_global_failures()`、`_flight_precheck()`：先看公共安全。
5. `_update_takeoff()`、`_update_hover()`、`_update_cross_obstacles()`：主线前半段。
6. `_update_passage_align()`、`_current_passage_target()`、`_update_passage_cross()`：门环状态。
7. `_gate_observation_pending()`、`_track_passage_visibility()`、`_gate_cleared_in_hold()`：最容易被追问的观测、连续可见和越门判定。
8. `_update_qr_inspect()`、`_update_pad_search()`、`_update_pad_approach()`、`_update_land()`：视觉到降落。
9. `_update_safe_hold()`、`_recovery_blockers()`、`_transition()`：失败和单出口。
10. `src/mission_control/scripts/mission_node.py:90` 起：ROS 回调、目标发布、服务调用。

一句话读法：每个状态 handler 只回答三件事——它在等什么、当前目标是什么、满足什么条件后走哪个出口。

## 6. 关键失败案例与修复

| 失败现象 | 根因 | 修复 | 当前证据 |
| --- | --- | --- | --- |
| PX4 SITL 尚未 ready 就解锁，3 次失败后 ABORT | 状态机重试窗口与 SITL 启动时间不匹配 | bringup 将动作超时调到 12 s、服务最大失败数调到 10 | seed 42 后续可完成解锁和起飞；属于启动容错经验值 |
| 非法识别 mock 导致 `QR_INSPECT/SAFE_HOLD` 振荡 | mock 在 `SAFE_HOLD` 时改发合法空数组，输入语义变了 | mock 持续注入非法输入；状态机恢复仍要求新鲜有效流 | ROS mock invalid recognition 场景修复后只进一次 `SAFE_HOLD` 再 ABORT |
| 首门刚看到一帧就切精确对齐，随后失锁 | 单帧可见和未完整 XYZ 到位 | 完整 XYZ 到观测点，连续 3 个不同时间戳可见 | 纯逻辑 45/45；历史 seed 42 先部分后完整通过 |
| 穿越中门出画，状态机回跳或卡在 SAFE_HOLD | 已对齐门在近平面必然短暂失锁，却被要求持续可见 | 对齐成功后锁存中心和高度，只完成一次固定距离穿越；视觉流、横向/高度窗口仍检查 | visible=false 穿越、未提交中心、离窗和流超时回归 |
| 第二门未出现在画内，不能从首门直接去对齐点 | 门间视野和地图几何差异 | 第二门独立观测点、连续可见后才精确对齐 | 历史 seed 42 两门完整通过 |
| 随机门在其他门道，固定观测点连续 274 帧看不到门心 | 观测位置只覆盖 seed 42 的中心门道，不等于门检测失效 | 按任务书几何主动搜索三条门道，仍要求新鲜可见后才穿越 | seed 7 回放证据定位；三点搜索由纯逻辑覆盖，整机待复飞 |
| 近柱顶时 Livox 数秒没有回波，感知无法输出障碍 | 传感器可见性随位置和高度退化 | 柱区入口先爬升到 2.0 m，任务书柱高 1.5 m；APF 和输入有效性仍保留 | 设计保留约 0.35 m 最坏中心净空，整机待复飞 |
| 二维码区域被 YOLO 识别成降落图片，最终落在 QR 附近 | 图片检测器对图案有交叉误报 | QR 框内候选排除、PAD 候选位置容差、LAND 前与 `pad:<QR类别>` 新鲜匹配复核 | #88 回放把同类错误 `pad:doubao` 33 次降到 0，QR `doubao` 仍保留 20 次 |
| 感知超时后仍拿旧目标前进 | 只看 latch 或 last message，不看时效 | 每类输入检查 `header.stamp`；`SAFE_HOLD` 恢复需重新过输入检查 | 位姿、障碍、门、识别超时测试 |
| map 原点重置被静默接受 | 无独立定位世代号 | 用位置跳变与最大速度粗检，超限 ABORT | FCU 断连/map jump 测试；不能声称识别所有静默重置 |

## 7. 测试证据与边界

### 当前可执行回归

2026-12-05 本机执行 `python src/mission_control/test/test_state_machine.py`：**45/45 通过**。测试覆盖正常门主线、空识别、重复时间戳、输入断流、非法标签、QR 三个周期、PAD 类别和候选区、LAND 前复核、三条门道搜索与耗尽、门环失锁、`SAFE_HOLD` 恢复、ABORT、服务失败、位姿超时、状态集合和生产发布边界。另有启动契约 6/6、随机 seed 选择 2/2。

### 历史 ROS mock

`src/mission_control/docs/validation.md` 记录 Linux VM 曾执行 24 项 rostest，0 errors/0 failures，并对 normal、empty、stalled、invalid 等场景做了 ROS mock。该记录能证明 ROS 适配层的服务 mock 和状态发布曾工作，不证明 Gazebo 飞行动力学。

### seed 42 整机

历史提交 `4e5bef1` 的记录为：

- 状态链：`INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> GATE_ALIGN -> GATE_CROSS -> GATE_ALIGN -> GATE_CROSS -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE`
- 二维码：`doubao`
- 完成时间：`75.752 s`
- 最终 Gazebo 真值位置约 `(5.278, -3.998, 0.059)`，`pad_doubao` 中心 `(5.5, -4.0)`，水平误差约 `0.223 m`
- 柱区最近水平中心距记录 `0.4012 m`，未发现进入柱体投影

这些是单架次历史记录。当前 `cb197bd` 比该架次包含后续门观测等待修改，因此不能说“当前代码已经再次完成同一结果”。多 seed 仍为 **1/3**，seed 7 与 2026 未完成。

还应主动指出文档内部有一处旧状态：`validation.md` 末尾“seed 42 尚未完成”的段落早于顶部 `4e5bef1` 的 PASS 记录。答辩以带有 commit、日志和 Release 校验和的最新记录为准，同时承认文档需要后续统一。

## 8. 现场演示方案

### 方案 A：只演示可重复逻辑，风险最低

```bash
python src/mission_control/test/test_state_machine.py
roslaunch mission_control bringup.launch seed:=42 gui:=false
rostopic echo /mission/state
rostopic echo /mission/goal
```

前一条应显示 45/45。若现场只允许短演示，不必等待真实飞行，改为展示历史状态日志和 Release 文件校验。

### 方案 B：展示历史主证据

准备三样东西：

1. `validation.md` 中 `4e5bef1` 的完整状态序列和时间。
2. seed 42 的两道门、QR 连续三帧、`PAD_APPROACH -> LAND -> DONE` 日志片段。
3. 原始 Livox Release 的下载链接和 SHA-256：`2b3eeed1e2c51b000cab01411360ce3192f18f75c3b3dda16753ad26cca74da2`。

展示时先说“这是历史架次”，再指出 commit、seed、输入类型和时间窗。禁止把回放日志说成现场实时飞行。

### 方案 C：完整实时 launch

必须依次确认：

- 只有一个 Gazebo，没有并行占用。
- `/livox/lidar`、`/usb_cam/image_raw`、`/usb_cam/camera_info`、`/mavros/local_position/pose` 持续出帧。
- `/mavros/setpoint_raw/local` 在 OFFBOARD 前已有稳定流。
- `/vision/passage_targets` 和 `/vision/recognitions` 外层层级时间有效。
- 准备中止方案和安全观察人。

如果实时环境未就位，不要临场重新装依赖或启动第二个 Gazebo。改播备份证据。

## 9. 评委会追问与参考回答

| 问题 | 参考回答 | 易错点 |
| --- | --- | --- |
| 为什么把状态机和 ROS 分开？ | 决策逻辑可脱离 ROS 做确定性回归，ROS 层只做消息和服务翻译；飞控未启动时也能复现异常状态。 | 不要说“Python 方便”作为唯一原因。 |
| `latch=true` 是否意味着数据一直有效？ | 不是。latch 只保留最后一条消息，任务仍按 `header.stamp` 检查时效。 | 混淆“收到消息”和“数据新鲜”。 |
| 为什么无人机制造 20 Hz setpoint，而任务节点只有 20 Hz 更新？ | setpoint 连续流由 planning_avoidance 30 Hz 维护；mission 的 20 Hz 是任务状态检查频率，两者职责不同。 | 不要说 mission 也在发控制。 |
| 为什么门不可见时还能继续一小段？ | 只有完成连续可见和完整 XYZ 对齐后才提交一次固定方向、固定距离穿越；横向/高度离开窗口或视觉流失效立即停。普通历史位姿不能开始或恢复对齐。 | 把任意旧位姿都当成 commit，或无限延长穿越。 |
| 为什么需要 3 帧？ | 单帧可能有瞬时错配；要求不同 image stamp，重复回调或重复时间戳不增加计数。 | 说成“连续 3 秒”。实际是 3 个不同图像周期。 |
| 为什么有 `SAFE_HOLD` 后还会 `ABORT`？ | `SAFE_HOLD` 是可恢复悬停；5 s 内输入仍不恢复，长时间悬停也可能危险，因此终止。 | 把 `SAFE_HOLD` 当永久状态。 |
| seed 42 通过是否足够？ | 不够。测试会重新随机布局，必须至少验证 seed 7、2026 并扩展；当前只有 1/3。 | 用“主线已闭环”代替“多 seed 已通过”。 |
| 双项门环为什么没演示？ | 默认模式选门，`RETURN_CORRIDOR` 明确禁用；双项需要额外的返回、状态切换和两套证据，当前没有。 | 指着枚举说已经完成。 |
| 为什么有 QR 真值时不能直接订阅？ | 真值只能用于测试断言。控制链订阅真值会绕过视觉任务，无法证明视觉功能。 | 说“为了提高稳定性”而承认作弊。 |
| 哪些数据你认为最不可靠？ | 近门可见性、近柱 Livox 回波、map 原点和时间同步；这些都已做失败保护，但仍是下一轮验收重点。 | 只答“视觉不好”，没有接口层面的原因。 |

## 10. 8–10 分钟讲解结构

| 时间 | 内容 |
| --- | --- |
| 0:00–0:40 | 任务目标和四人边界；先画数据流，强调唯一 setpoint 所有者 |
| 0:40–2:20 | 状态序列、INIT/setpoint 预检、INIT 到 `CROSS_OBSTACLES` |
| 2:20–4:20 | 两道门：观测点、完整 XYZ、连续 3 帧、越门确认、第二门交接 |
| 4:20–5:40 | QR 三周期、PAD 搜索、候选区、LAND 前复核 |
| 5:40–7:10 | 三个失败案例：启动解锁、门失锁、QR/PAD 误标；对应修复和测试 |
| 7:10–8:20 | seed 42 证据、1/3 seed、当前代码未复飞、双项未实现 |
| 8:20–9:20 | 回放命令或历史日志，给评委一个可核验入口 |
| 9:20–10:00 | 团队分工与学习体会，交接到下一模块 |

## 11. 学习体会（基于代码事实，不虚构亲历）

可以这样表述，而不是编造“当时我在现场看到”：

> 从这套实现里得到的核心认识是，集成不是把所有节点放进一个 launch，而是把每个节点的失败语义、时间基准和唯一写权限固定下来。状态机看似是流程代码，真正困难的是决定何时不能前进：视觉空结果、点云 `valid=false`、setpoint 反馈中断都必须有不同但可解释的降级路径。第二个体会是证据比结论重要，同一架次的 commit、seed、状态、原始输入和真值缺一不可。若只有“最终显示 DONE”，无法判断是感知、控制正确完成任务，还是测试真值或偶然布局掩盖了问题。
