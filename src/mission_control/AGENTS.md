# mission_control — Agent 规则

方向：集成（本包负责人兼任全队集成负责人）。
职责：任务状态机（起飞、穿门/穿环、识别二维码/图片、降落），发布 /mission/goal 与 /mission/state；维护 launch/bringup.launch 的节点接入；负责多 seed 集成测试与合入顺序。
本包额外维护共享资产：src/airhust_complete_mission（地图包）、src/mission_msgs、docs/interfaces.md、.github/。改动地图包时保持任务书规则不变。
集成测试：roslaunch mission_control bringup.launch seed:=<N> gui:=false，至少覆盖 3 个不同 seed，PR 中附结果。

## 最小任务状态机

生产节点 `scripts/mission_node.py` 只能发布 `/mission/goal` 与 `/mission/state`，两者均 latch=true；
禁止发布任何 setpoint，禁止订阅 `/mission/qr_text` 或 Gazebo 测试真值。状态逻辑在
`scripts/mission_state_machine.py`，只能使用 docs/interfaces.md 登记的 16 个大写状态。
默认穿门，`passage_mode=ring` 为备选；RETURN_CORRIDOR 第一版保持关闭。

所有计时使用 ROS time。门环或图片结果过期后不得继续推进；SAFE_HOLD 恢复必须重新检查
当前输入有效。点云失效由本节点进入 SAFE_HOLD，避障节点依据 `/mission/state` 安全悬停。
新增阈值必须注册为 ROS 私参，并在 README 写明默认值和依据。
首门搜索只能使用已登记的 map 参数目标，不得读取 Gazebo 真值。视觉流有效时，目标缺失或
visible=false 只表示不能用当前位姿精确通过，可按固定门道几何继续搜索；输入超时、无效输入
或六点搜索耗尽时必须 SAFE_HOLD。获得新鲜 visible=true 后才允许进入精确对齐和穿越。
首门观测点到位必须同时满足 XY 与 Z 容差，仅越过观测点 x 不算到位；水平超差时
即使 x 已越过观测点也必须保持观测中，不得提前切精确对齐。精确对齐和 SAFE_HOLD 恢复使用
`gate1_visible_cycles` 个不同时间戳的连续可见观测，默认 3 帧；不得用单帧可见或重复时间戳
触发恢复，也不得让 visible=false 后的历史位姿继续穿越。首门 GATE_ALIGN 目标高度使用
`gate1_align_z` 私参，默认 1.60 m；GATE_CROSS 仍使用视觉通道中心，第二道门和方环不受影响。

纯逻辑回归：`python3 src/mission_control/test/test_state_machine.py`。
构建后回归：`catkin_make run_tests_mission_control && catkin_test_results`。
完整三 seed 记录保存在本包 docs/validation.md；未实际运行的项目必须标为待测，不得虚构结果。
`scripts/mock_mission_input.py` 仅用于 ROS mock 测试，不是生产节点；禁止加入生产 bringup，
禁止与真实 MAVROS/感知发布者同时运行，禁止让它发布底层 setpoint 或使用任务测试真值。

## 上游 seed 支持

`mission.launch` 的 `seed` 默认 `-1`，表示由系统随机源选择并记录新布局；显式非负 seed 会传给 `mission_spawner` 并调用 `random.seed(seed)`。因此集成测试可按 seed 精确复现布局：`roslaunch mission_control bringup.launch seed:=<N> gui:=false`。对照两轮启动时，取 `spawn_random.py` 日志中的 `LAYOUT seed=...` 一行即可。
