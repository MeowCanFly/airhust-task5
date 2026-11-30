# mission_control — Agent 规则

方向：集成（本包负责人兼任全队集成负责人）。
职责：任务状态机（起飞、穿门/穿环、识别二维码/图片、降落），发布 /mission/goal 与 /mission/state；维护 launch/bringup.launch 的节点接入；负责多 seed 集成测试与合入顺序。
本包额外维护共享资产：src/airhust_complete_mission（地图包）、src/mission_msgs、docs/interfaces.md、.github/。改动地图包时保持任务书规则不变。
集成测试：roslaunch mission_control bringup.launch seed:=<N> gui:=false，至少覆盖 3 个不同 seed，PR 中附结果。

## 上游 seed 支持

`mission.launch` 的 `seed` 已作为私参 `~seed` 传入 `mission_spawner`，`spawn_random.py` 在随机选择前调用 `random.seed(seed)`。因此集成测试可按 seed 精确复现布局：`roslaunch mission_control bringup.launch seed:=<N> gui:=false`。对照两轮启动时，取 `spawn_random.py` 日志中的 `LAYOUT seed=...` 一行即可。
