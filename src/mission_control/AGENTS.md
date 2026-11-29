# mission_control — Agent 规则

方向：集成（本包负责人兼任全队集成负责人）。
职责：任务状态机（起飞、穿门/穿环、识别二维码/图片、降落），发布 /mission/goal 与 /mission/state；维护 launch/bringup.launch 的节点接入；负责多 seed 集成测试与合入顺序。
本包额外维护共享资产：src/airhust_complete_mission（地图包）、src/mission_msgs、docs/interfaces.md、.github/。改动地图包时保持任务书规则不变。
集成测试：roslaunch mission_control bringup.launch seed:=<N> gui:=false，至少覆盖 3 个不同 seed，PR 中附结果。

## 已知上游问题

mission.launch 声明了 seed arg 但未传给 spawner，spawn_random.py 也未播种，当前随机布局不可复现。把 seed 接入 spawn_random.py（如通过 rospy 私参 random.seed）是本包负责人的第一项上游修复任务，修复前多 seed 集成测试只能验证鲁棒性，无法精确复现单次布局。
