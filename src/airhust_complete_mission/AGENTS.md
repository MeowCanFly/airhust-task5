# airhust_complete_mission — Agent 规则

上游地图与仿真包，来自官方关卡模板，属于共享资产。只有集成负责人（mission_control 包主）可以修改，其他方向的 Agent 一律不得改动本包。
修改约束：保持任务书规则（随机布局、评分要素、出生点）不变；launch/mission.launch 的对外 arg 接口保持兼容。
`seed` 默认 `-1` 时必须选择并记录新的随机种子；显式非负 `seed` 必须保持同 seed 可复现。
原始说明见 docs/upstream-README.md，任务规则见 docs/第五关任务书.pdf。
