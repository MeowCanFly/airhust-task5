# AirHust 第五关答辩材料

> 最终候选代码快照：`b0dbd29`（评测分支）
> 整理日期：2026-12-05
> 本目录只包含答辩文档，不改变实现、接口或测试结论。

这套材料供集成、视觉、点云、避障四个方向独立答辩，也供全队在答辩前进行交叉提问。每份指南都按同一顺序组织：负责内容、输入输出、原理、代码阅读路线、失败与修复、测试证据、现场演示、学习体会和评委问答。

## 先读哪一份

- 全队先读 [一页团队协作总览](team-overview.md)，统一任务目标、模块边界、证据状态和演示顺序。
- 集成负责人读 [集成答辩指南](integration.md)。
- 视觉负责人读 [视觉答辩指南](vision.md)。
- 点云负责人读 [点云答辩指南](pointcloud.md)。
- 避障负责人读 [避障答辩指南](avoidance.md)。

## 答辩时必须守住的四个事实

1. **任务主线只选择一个穿门或穿环流程。** 当前默认实现为两道门；`RETURN_CORRIDOR` 和“门、环双项都完成”没有启用，不能声称已经实现双项加分。
2. **seed 42 有一次 committable 证据记录的完整主线通过。** 状态序列到达 `DONE`，二维码为 `doubao`，落点相对真实 `pad_doubao` 中心约 `0.223 m`。这是历史实飞证据，不代表当前 `cb197bd` 在 seed 7、2026 也已通过。
3. **最终候选 `b0dbd29` 的三 seed 验收为 3/3。** seed 42、7、2026 均从 `INIT` 到 `DONE`，二维码依次为 `doubao`、`qianwen`、`pangu`，对应图片均正确。
4. **近距制动已经通过算法和模拟验证，但真实整机硬制动尚无一次完整证据。** seed 42 的记录中，最近柱位附近没有形成对应的 `ObstacleArray`，所以不能把“最近距离较小”写成“近距安全层已在真机触发”。

## 证据等级

本目录统一使用以下四种标签，避免把不同强度的证据混在一起。

| 标签 | 含义 | 可以怎么说 | 不能怎么说 |
| --- | --- | --- | --- |
| A：当前可重复回归 | 2026-12-05 在当前 Windows 工作区实际运行的纯 Python 测试 | “本次材料自检通过” | “ROS/Gazebo 已验收” |
| B：已提交的实飞/回放记录 | 仓库 README、validation、Release 校验和与日志中有明确 commit、输入类型、seed 和时间窗 | “历史记录显示……” | “当前提交必然复现” |
| C：离线样本或模型指标 | rosbag、静态图片、合成布局、模型测试集 | “在这个数据集上……” | “对所有随机场景都有效” |
| D：未完成或待验证 | 代码已有设计但缺真实闭环、缺多 seed 或缺现场证据 | “已实现，尚未完成验收” | 把设计意图当作通过结果 |

## 本次材料自检

2026-12-05 在当前工作区只读执行了以下回归：

| 范围 | 命令或方式 | 结果 |
| --- | --- | --- |
| 集成纯状态机 | `python src/mission_control/test/test_state_machine.py` | 47/47 通过 |
| 集成启动契约 | `python src/mission_control/test/test_evaluation_contract.py` | 6/6 通过 |
| 随机 seed 选择 | `python src/airhust_complete_mission/test/test_spawn_seed.py` | 2/2 通过 |
| 避障 APF 核心 | `python src/planning_avoidance/tests/test_apf_core.py` | 44/44 通过 |
| 避障 ROS 节点桩 | `python src/planning_avoidance/tests/test_avoidance_node.py` | 66/66 通过 |
| 避障自检逻辑 | `python src/planning_avoidance/tests/test_selfcheck.py` | 26/26 通过 |
| 避障布局回归 | `python src/planning_avoidance/tests/test_layout_regression.py` | 100 布局 × 5 航线 = 500/500 通过 |
| 视觉纯 Python 检测与几何 | 六个 `test_*.py` 离线测试 | 30/30 通过 |
| 点云 C++/ROS | 当前 Windows 无 ROS/PCL，未执行 | 只引用 CI、VM 和历史记录，不声称本次通过 |
| `catkin_make`、ROS mock、Gazebo | 当前 Windows 环境不可执行 | 待 Linux/Noetic VM 或干净克隆现场验收 |

## 推荐答辩主线

团队演示不要从参数表开始。建议先用 45 秒说明比赛任务和四个模块的单向数据流，再用一条 seed 42 的成功状态序列建立主线，随后由四个成员分别回答“你负责哪一段、输入从哪里来、输出到哪里去、失败时谁兜底”。最后主动说明多 seed 与双项加分未完成，展示团队知道边界而不是回避边界。

建议总口径：

> 我们完成的是一条以穿门为主线的可集成任务链：点云把柱体变成 `ObstacleArray`，避障把目标和障碍变成唯一 setpoint 流，视觉把二维码、图片和门环变成任务观测，mission_control 负责状态和 MAVROS 服务。最终候选已在 seed 42、7、2026 三轮完成 `INIT -> DONE`；门加环双项流程仍未启用。
