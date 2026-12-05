# airhust-task5 · 第五关综合任务

AirHust 2026 梯队任务第五关。四人小队协作完成无人机综合任务（穿门/穿环、二维码与图片识别、点云避障）。
任务规则与评分标准见 [第五关任务书](docs/第五关任务书.pdf)，原始关卡说明见 [upstream-README](docs/upstream-README.md)。
全部交付与答辩文档入口见 [docs/README.md](docs/README.md)。首次参加答辩的队员先读
[零基础术语手册](docs/defense/glossary.md)，再按 [答辩总入口](docs/defense/README.md)
选择自己的材料。

## 当前验收状态

最终生产代码基线为 `ef1e4fb`。最终整机候选 `b8afaae` 与该提交的生产代码一致；
`ef1e4fb` 相对候选仅补充验收和视觉交接文档。

- 该生产代码基线的 CI run `47491585056` 通过。
- 在最终文档收尾时重新执行集成状态机 **61/61**、启动契约 **6/6**，均通过。
- 最终候选的核心 seed 42、7、2026 均从 `INIT` 到 `DONE`，完成时间依次为
  **69.60、73.50、75.45 s**；二维码依次为 `doubao`、`qianwen`、`pangu`。
- 动态首门 hint 在 seed 42 的 30.85 s、seed 2026 的 32.00 s 实际触发。
- seed 2 的原始相机架次为 **PASS**，92.85 s `DONE`；视觉发布链已单独审计。
- seed 2026 修复第二门错侧后，默认 launch 原图复飞中两门目标错侧为 **0**。

历史候选 `cdda418` 曾完成全工作区 **258 tests**，并记录过落点误差
`0.145/0.221/0.117 m` 和柱体净空 `0.597/0.703/0.677 m`。这些数字继续作为历史证据，
不能写成最终 `ef1e4fb` 的新测试数或新真值复测结果。

当前验收边界：

- 完成的是核心三 seed，**不是 10/10 seed**；最终阶段已停止扩展飞行。
- “门 + 环”双项加分流程未启用，`RETURN_CORRIDOR` 会被明确拒绝。
- 低空近柱时 Livox 可能没有原始回波；这不是点云算法能凭空恢复的输入。
- #47/#80 的受控失锁、固定偏航和近柱联合专项仍作为残余风险保留。

详细最终结论见 [最终验收报告](docs/final-acceptance.md)、
[提交评测就绪度](docs/evaluation-readiness.md)、
[集成答辩手册](src/mission_control/docs/defense-guide.md) 与
[集成验证记录](src/mission_control/docs/validation.md)。

## 目录结构

```
├── AGENTS.md                  # Agent 工作规则（全仓库生效）
├── docs/
│   ├── interfaces.md          # 节点间接口契约（草案，改动先开 issue 通报）
│   ├── task-breakdown.md      # 任务书拆解、分工与一周计划
│   ├── upstream-README.md     # 原始关卡说明
│   └── 第五关任务书.pdf
├── src/
│   ├── airhust_complete_mission/  # 地图与仿真包（上游资产，仅集成负责人可改）
│   ├── mission_msgs/              # 共享消息定义（改动先开 issue 通报）
│   ├── perception_pointcloud/     # 点云
│   ├── perception_vision/         # 视觉
│   ├── planning_avoidance/        # 避障
│   └── mission_control/           # 任务状态机 + 集成（含 bringup.launch）
└── .github/                   # CI、CODEOWNERS、PR/issue 模板
```

仓库根目录即 catkin 工作区根，`build/`、`devel/`、`logs/` 均已忽略。

## 构建与运行

标准环境为 Ubuntu 20.04 + ROS Noetic。提供的 VM 已包含 `~/airhust_ws` 与 `~/PX4-Autopilot`，按下面方式配置依赖。

```bash
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

# 首次构建前创建 catkin 顶层软链（已被 .gitignore 忽略）
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt

catkin_make
source devel/setup.bash --extend

# 只跑地图仿真，headless 模式已验证
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false

# 跑完整任务（地图 + 各功能节点）
# 省略 seed 时每次自动选择新布局；显式传 seed 时布局可复现
# SSH headless 环境若相机无图像，先确认标准 VM 的图形会话可用并 export DISPLAY=:0
roslaunch mission_control bringup.launch gui:=false
roslaunch mission_control bringup.launch seed:=42 gui:=false
```

Livox 仿真负载较高，不要并行启动多个 Gazebo 实例。实际传感器 topic、frame 和坐标转换见 [interfaces.md](docs/interfaces.md)。

## 协作流程

1. 每个任务对应一个 GitHub issue，指定一名负责人。Agent 的每次会话对着一个 issue 干活。
2. 从 `main` 拉短生命周期分支，命名 `feat/<包名>-<功能>` 或 `fix/<包名>-<问题>`。
3. 只改自己负责的包。跨包需求先在 issue 里提出。
4. 改动 `mission_msgs`、`docs/interfaces.md`、地图包属于接口变更，先开接口评审 issue 并 @ 受影响的负责人，随后直接提 PR，不必等批复。
5. 提 PR 关联 issue（`Closes #xx`），按模板写明验证方式。CI 编译通过后，本人或自己的 Agent 即可 squash 合并（`gh pr merge --squash --delete-branch`）。CODEOWNERS 的 review 请求只起通知作用。
6. `main` 分支保护，禁止直接 push，禁止 force push。
7. 每个人在自己独立的 clone 或 git worktree 里运行 Agent，避免两个 Agent 写同一个工作目录。

包与负责人的对应关系见 [.github/CODEOWNERS](.github/CODEOWNERS)。Agent 的完整工作规则见 [AGENTS.md](AGENTS.md)。

## 独立开发与测试

接口契约（[docs/interfaces.md](docs/interfaces.md)）定好后，各方向用 rosbag 回放或 mock publisher 即可独立开发，无需等其他人模块跑通。建议录几组不同 seed 的仿真 rosbag 作为公共测试数据。

## 参考实现

前四关的代码与报告在培训仓库 airhust_tutorial2026_ws 中。视觉方向第四关的完整实现在 3关/airhust_tutorial26_vision_lab/src/vision_mission（识别器模块、launch 参数化、单元测试），第五关视觉包优先复用其中的 detectors 结构。避障与点云方向的第三关练习在 3关/airhust_tutorial26_collision_avoidance 与 3关/airhust_tutorial26_pcl_ws。
