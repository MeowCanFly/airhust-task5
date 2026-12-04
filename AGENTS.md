# AGENTS.md — 仓库级 Agent 工作规则

本仓库由 4 名队员和各自的编码 Agent 共同维护。任何 Agent 在本仓库工作时必须遵守以下规则。各包内的 AGENTS.md 与本文件叠加生效。

## 项目环境

- ROS1 Noetic + PX4 SITL + Gazebo，catkin 工作区，仓库根目录即工作区根
- 功能包全部在 `src/` 下，构建与运行只在 Linux（原生或 WSL）进行
- 任务规则见 `docs/第五关任务书.pdf`，节点接口契约见 `docs/interfaces.md`

## 构建与验证

```bash
# 标准 VM 中的依赖工作区与 PX4
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt  # 仅首次
catkin_make
source devel/setup.bash --extend
# 已验证的 headless 地图冒烟命令
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false
```

提交前必须通过 `catkin_make`。无法在本机运行仿真时，用 rosbag 回放或 mock publisher 验证，并在 PR 中如实写明验证程度。
完整任务节点接入后使用 `roslaunch mission_control bringup.launch seed:=42 gui:=false`。Livox 仿真负载较高，不要并行启动多个 Gazebo 实例。

## 硬性约束

1. 只修改自己负责的包。包与方向的对应关系见下表，负责人账号见 `.github/CODEOWNERS`。
2. `src/airhust_complete_mission`、`src/mission_msgs`、`docs/interfaces.md`、`.github/`、根 `AGENTS.md` 是共享资产。改动前先开 issue 说明改动并 @ 受影响的负责人，然后可以直接动手提 PR，不必等批复。合入后在 issue 里通知全队。
3. 节点间只通过 `docs/interfaces.md` 登记的 topic/service 通信。禁止跨包 import 其他包的 Python 模块，禁止直接读取其他包源码中的常量。
4. 禁止 force push，禁止直接向 `main` 提交。所有改动走分支 + PR，分支命名 `feat/<包名>-<功能>` 或 `fix/<包名>-<问题>`。
5. 单次改动保持在一个功能点内。需要大改时先拆成多个 issue，分多个 PR 提交。
6. 不得提交构建产物、rosbag、数据集和训练输出。只有经过验收的首选模型可以随仓库发布，必须在模型目录记录来源、指标、文件大小和 SHA-256，其他权重继续忽略。

## 跨组仿真数据同步

- 跨组回放、复测和验收所需的 rosbag 及复现附件统一上传到本仓库的 GitHub Release。发布者用 Release 下载链接取回文件并核对 SHA-256，再到对应 Issue 交接。
- Issue 写明下载链接、SHA-256、代码提交或 PR、seed、仿真时间窗和待复核项，并注明适用的 topic、真值和录制限制。分卷同时提供顺序与拼接后的 SHA-256。
- 在 Issue 中分别记录可下载、接收方确认校验和复核完成。复测数据更新时发布新附件并记录新校验值，保留旧链接供对照。

## 提交规范

- commit message 格式 `<type>(<scope>): <描述>`，type 取 feat / fix / docs / refactor / test / chore，scope 用包名
- PR 描述关联 issue（`Closes #xx`），并按 PR 模板写明验证方式
- Agent 生成的改动由运行它的人负责，开 PR 前本人先过一遍 diff
- CI（build）通过后，本人或自己的 Agent 可以直接 squash 合并自己的 PR（`gh pr merge --squash --delete-branch`），无需他人审批。CI 失败先修复再合并，禁止绕过检查

## 包与方向

| 包 | 方向 | 负责人 | 职责 |
| --- | --- | --- | --- |
| perception_pointcloud | 点云 | @Ivonne327 | 点云处理，输出障碍物信息 |
| perception_vision | 视觉 | @Citrate657 | 二维码/图片识别，门/环检测 |
| planning_avoidance | 避障 | @March621 | 人工势场避障，输出 mavros 控制指令 |
| mission_control | 集成 | @HZ7-cat | 任务状态机、bringup、多 seed 集成测试 |
| airhust_complete_mission | 上游 | @HZ7-cat | 地图与仿真，仅集成负责人维护 |
| mission_msgs | 共享 | @Citrate657 | 消息定义，改动需接口评审 |

@Citrate657 是总负责人，负责共享资产、跨方向协调与最终决策。@HZ7-cat 是集成负责人，负责集成包和上游地图包。
