# airhust-task5 · 第五关综合任务

AirHust 2026 梯队任务第五关。四人小队协作完成无人机综合任务（穿门/穿环、二维码与图片识别、点云避障）。
任务规则与评分标准见 [第五关任务书](docs/第五关任务书.pdf)，原始关卡说明见 [upstream-README](docs/upstream-README.md)。

## 目录结构

```
├── AGENTS.md                  # Agent 工作规则（全仓库生效）
├── docs/
│   ├── interfaces.md          # 节点间接口契约（草案，改动先开 issue 通报）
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

需要 ROS Noetic + PX4 SITL + Gazebo 环境（Linux 或 WSL），并已完成前四关的教程工作区。

```bash
# 在仓库根目录，先 source 教程工作区以提供 px4 / simulation / mavros 等依赖
source ~/airhust_tutorial2026_ws/devel/setup.bash

# 首次构建前创建 catkin 顶层软链（已被 .gitignore 忽略）
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt

catkin_make
source devel/setup.bash

# 只跑地图仿真
roslaunch airhust_complete_mission mission.launch

# 跑完整任务（地图 + 各功能节点，节点在 bringup.launch 中接入）
roslaunch mission_control bringup.launch seed:=42 gui:=false
```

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
