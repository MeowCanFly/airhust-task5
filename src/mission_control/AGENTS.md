# mission_control — Agent 规则

方向：集成（本包负责人兼任全队集成负责人）。
职责：任务状态机（起飞、穿门/穿环、识别二维码/图片、降落），发布 /mission/goal 与 /mission/state；维护 launch/bringup.launch 的节点接入；负责多 seed 集成测试与合入顺序。
本包额外维护共享资产：src/airhust_complete_mission（地图包）、src/mission_msgs、docs/interfaces.md、.github/。改动地图包时保持任务书规则不变。
集成测试：roslaunch mission_control bringup.launch seed:=<N> gui:=false，至少覆盖 3 个不同 seed，PR 中附结果。

## 随机布局复现

mission.launch 已把 `seed` arg 作为私参传给 `mission_spawner`，spawn_random.py 在 `main()` 中调用 `random.seed(rospy.get_param("~seed", 0))`。同一 seed 的柱子布局、门、方环、二维码与图片顺序可精确复现。

状态机节点为 `scripts/mission_node.py`，由 `bringup.launch` 启动；`mock:=true` 时只发布 `/mission/goal` 与 `/mission/state`，不调用 mavros OFFBOARD/ARM 服务，便于无 PX4 环境调试。
