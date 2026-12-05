# 文档索引

本仓库新增和维护的说明、验收、答辩与交接材料统一使用 Markdown 归档。
`第五关任务书.pdf` 是官方只读原始依据，不从交付文档中替代或改写。

## 任务依据

- [第五关任务书.pdf](第五关任务书.pdf)：官方任务、地图、流程和评分口径。
- [upstream-README.md](upstream-README.md)：官方关卡背景、随机性、提交与答辩要求。
- [interfaces.md](interfaces.md)：节点 topic/service、坐标系、消息语义和安全契约。

## 方案与进度

- [task-breakdown.md](task-breakdown.md)：任务拆解、坐标、模块分工和推进顺序。
- [m2-baseline.md](m2-baseline.md)：标准 VM 的传感器、公共数据与已知环境问题。
- [midterm-report-1.md](midterm-report-1.md)：第一次中期归档。
- [midterm-report-2.md](midterm-report-2.md)：第二次中期归档。
- [midterm-report-3.md](midterm-report-3.md)：第三次中期归档。

## 评测与验收

- [evaluation-readiness.md](evaluation-readiness.md)：按任务书得分点核对实现、证据、差距、
  干净克隆最短操作、三 seed 矩阵、异常注入、证据模板和提交前清单。
- [final-acceptance.md](final-acceptance.md)：`ef1e4fb` 最终代码、核心三 seed、
  seed 2 原图架次、证据等级和残余边界。
- [../src/mission_control/docs/validation.md](../src/mission_control/docs/validation.md)：
  集成状态机、构建、失败语义与历史整机验证的原始记录。
- [../src/planning_avoidance/README.md](../src/planning_avoidance/README.md)：APF 参数、
  安全行为、回归和当前验证边界。
- [../src/perception_pointcloud/README.md](../src/perception_pointcloud/README.md)：点云管线、
  回放指标、近场修复和环境依赖。
- [../src/perception_vision/README.md](../src/perception_vision/README.md)：QR、PAD、门环
  检测、实时回放指标和模型信息。

## 答辩材料

- [defense/README.md](defense/README.md)：答辩材料入口、最终口径和证据等级。
- [defense/glossary.md](defense/glossary.md)：面向零基础的 ROS、坐标、感知、
  控制、状态机和证据术语手册。
- [defense/team-overview.md](defense/team-overview.md)：团队分工、数据流、评分状态和
  一页协作总览。
- [defense/demo-script.md](defense/demo-script.md)：两/五/十分钟讲稿、四人三档口述、
  无 Gazebo 演示和失败后备方案。
- [defense/integration.md](defense/integration.md)：集成负责人答辩指南。
- [defense/vision.md](defense/vision.md)：视觉负责人答辩指南。
- [defense/pointcloud.md](defense/pointcloud.md)：点云负责人答辩指南。
- [defense/avoidance.md](defense/avoidance.md)：避障负责人答辩指南。
- [../src/mission_control/docs/defense-guide.md](../src/mission_control/docs/defense-guide.md)：
  集成状态机、ROS 适配、动态首门、安全恢复、逐函数讲解和 12 问答。

各包答辩与代码讲解主手册：

- [../src/mission_control/docs/defense-guide.md](../src/mission_control/docs/defense-guide.md)
- [../src/perception_vision/docs/defense-guide.md](../src/perception_vision/docs/defense-guide.md)
- [../src/perception_pointcloud/docs/defense-code-guide.md](../src/perception_pointcloud/docs/defense-code-guide.md)
- [../src/planning_avoidance/docs/DEFENSE_AND_CODE_GUIDE.md](../src/planning_avoidance/docs/DEFENSE_AND_CODE_GUIDE.md)

历史验收与详细数据附录：

- [../src/perception_vision/docs/final-handoff.md](../src/perception_vision/docs/final-handoff.md)
- [../src/perception_pointcloud/docs/defense-notes.md](../src/perception_pointcloud/docs/defense-notes.md)
- [../src/planning_avoidance/docs/FINAL_REPORT.md](../src/planning_avoidance/docs/FINAL_REPORT.md)

## 证据口径

| 等级 | 可证明 | 不能证明 |
| --- | --- | --- |
| 纯逻辑/单元测试 | 数据语义、状态迁移和边界条件 | ROS/Gazebo 闭环或飞行稳定性 |
| Noetic CI | 干净容器中的依赖解析、构建和自动测试 | PX4 SITL、相机、Livox 或碰撞 |
| rosbag/mock 回放 | 指定输入样本上的算法行为 | 新 seed 和动态飞行必然复现 |
| 单 seed SITL | 该提交、该 seed 的一条真实链路 | 随机布局总体通过 |
| 多 seed SITL | 已列出的不同布局稳定闭环 | 未运行 seed 或未记录的碰撞结论 |

提交前必须把“设计已实现”“单测通过”“历史实飞通过”“当前提交多 seed 通过”
分开书写，不得互相替代。
