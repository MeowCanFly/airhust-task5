# AirHust 第五关综合任务

AirHust 2026 梯队任务第五关的完整 ROS1/catkin 提交。无人机从 H 标起飞，在
1.2 m 高度稳定悬停 3 s，穿过随机柱区，完成两道门，识别二维码，到与二维码
类别匹配的地面图片上方降落。

任务规则见 [第五关任务书](docs/第五关任务书.pdf)，原始关卡说明见
[upstream-README](docs/upstream-README.md)，节点接口见
[docs/interfaces.md](docs/interfaces.md)。

## 提交物完整性

本仓库根目录就是 catkin 工作空间，团队自研源码全部位于 `src/`：

| 交付项 | 位置 | 状态 |
| --- | --- | --- |
| 6 个 ROS 包 | `src/` | 均含 `CMakeLists.txt` 和 `package.xml` |
| 节点、Python 模块、消息定义 | 各包源码目录 | 已提交 |
| 完整任务 launch | `src/mission_control/launch/bringup.launch` | 已接入全部功能包 |
| 地图/PX4/MAVROS launch | `src/airhust_complete_mission/launch/mission.launch` | 已提交 |
| 各模块调试 launch | 各包 `launch/` | 已提交 |
| 首选视觉模型 | `src/perception_vision/models/pad-yolo26n.onnx` | 已提交并记录 SHA-256 |
| 接口、构建、测试与评测说明 | 根 `docs/`、各包 `README.md` | 已提交 |

工作空间不包含 `build/`、`devel/`、日志、rosbag 或训练数据。PX4 Autopilot、
Gazebo、MAVROS 和 Livox ROS1 消息驱动属于标准 VM 外部依赖，仓库提供依赖说明和
完整构建步骤，但不复制这些上游工程。

首次构建前需要创建 catkin 约定的本地入口，该软链已被 `.gitignore` 忽略：

```bash
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
```

## 团队分工

| 成员 | 方向 | 负责内容 | 主要输出 |
| --- | --- | --- | --- |
| @HZ7-cat | 集成、地图 | 任务状态机、目标与飞控服务、bringup、随机地图和多 seed 验收 | `/mission/goal`、`/mission/state`、MAVROS 模式/解锁/降落服务 |
| @Citrate657 | 视觉、共享接口 | QR、三类图片、门环检测；消息与接口协调 | `/vision/recognitions`、`/vision/passage_targets` |
| @Ivonne327 | 点云 | Livox CustomMsg、柱体提取、失效语义 | `/pointcloud/obstacles` |
| @March621 | 规划避障 | APF、近距安全层、悬停锚点、门区航向、唯一 setpoint | `/mavros/setpoint_raw/local` |

`src/mission_msgs`、`src/airhust_complete_mission`、`docs/interfaces.md`、
`.github/` 和根 `AGENTS.md` 是共享资产。目录负责人见
[.github/CODEOWNERS](.github/CODEOWNERS)。

## 任务与主要难点

默认流程：

```text
INIT
 -> TAKEOFF
 -> HOVER_3S
 -> CROSS_OBSTACLES
 -> GATE_ALIGN -> GATE_CROSS
 -> GATE_ALIGN -> GATE_CROSS
 -> QR_INSPECT
 -> PAD_SEARCH
 -> PAD_APPROACH
 -> LAND
 -> DONE
```

主要难点：

- **随机场景：** 柱、门类型与门道、方环、二维码类别和图片顺序随 seed 改变。
- **坐标与时间：** 相机、Livox、MAVROS 使用不同 frame；`latch` 只保留最后一条消息，
  不等于数据新鲜。
- **门区可见性：** 下视相机近门平面时可能失锁，第二门还可能把侧墙误认成开口。
- **随机门道：** 固定观测点不能覆盖全部布局，需要多高度、多合法门道搜索。
- **近柱盲区：** 某些低空姿态下 Livox 没有柱面回波，点云不能凭空生成障碍。
- **控制稳定：** 单一 APF 会卡在正面障碍或目标近墙位置，SAFE_HOLD 重入也要防止漂移。
- **接口安全：** 感知、状态机和避障必须只有一个 setpoint 所有者，失效时要统一安全降级。
- **视觉闭环：** 二维码可能被图片模型误报，必须同时检查类别、候选区、多周期和时效。

## 仓库结构

```text
airhust-task5/
├── AGENTS.md
├── README.md
├── docs/
│   ├── interfaces.md
│   ├── task-breakdown.md
│   ├── final-acceptance.md
│   ├── evaluation-readiness.md
│   ├── m2-baseline.md
│   ├── midterm-report-*.md
│   ├── upstream-README.md
│   └── 第五关任务书.pdf
├── src/
│   ├── airhust_complete_mission/
│   │   ├── launch/mission.launch
│   │   ├── scripts/spawn_random.py
│   │   ├── models/livox_mid360/
│   │   └── worlds/
│   ├── mission_msgs/
│   │   └── msg/
│   ├── perception_vision/
│   │   ├── launch/{pad,passage,qr}.launch
│   │   ├── scripts/
│   │   ├── models/pad-yolo26n.onnx
│   │   └── test/
│   ├── perception_pointcloud/
│   │   ├── launch/pointcloud.launch
│   │   ├── include/、src/
│   │   ├── config/pointcloud.yaml
│   │   └── test/
│   ├── planning_avoidance/
│   │   ├── launch/{avoidance,selfcheck}.launch
│   │   ├── scripts/
│   │   └── tests/
│   └── mission_control/
│       ├── launch/bringup.launch
│       ├── scripts/mission_node.py
│       ├── scripts/mission_state_machine.py
│       └── test/
└── .github/
    ├── CODEOWNERS
    └── workflows/ci.yml
```

## 系统方案

### 总体数据流

```text
/livox/lidar ──> perception_pointcloud ──> /pointcloud/obstacles ─┐
                                                                  │
/usb_cam/image_raw ─┐                                             ▼
/usb_cam/camera_info├─> perception_vision ──> /vision/* ──> mission_control
/mavros/.../pose    ┘                                      │       │
                                                           │       └─> MAVROS 服务
                                      /mission/goal ───────┤
                                      /mission/state ──────┤
                                                           ▼
                                             planning_avoidance
                                                           │
                                                           └─> /mavros/setpoint_raw/local
                                                                     │
                                                                     ▼
                                                                PX4 / Gazebo
```

职责边界：

- 感知模块只报告 map 系观测，不决定任务阶段，不发布 setpoint；
- `mission_control` 发布 goal/state，并调用 OFFBOARD、arming 和 land 服务；
- `planning_avoidance` 是 `/mavros/setpoint_raw/local` 的唯一生产发布者；
- Gazebo world、`/gazebo/model_states`、`/mission/qr_text` 只用于离线判卷。

### mission_control

`mission_node.py` 是 ROS 适配层，`mission_state_machine.py` 是不依赖 ROS 的任务
决策层。所有迁移经 `_transition()` 统一更新状态版本、初始 goal、恢复信息和日志。

门区流程：

1. 地图包用带 `run_id` 的原子参数发布首门平面和合法门道；
2. 任务节点计算机门前 0.56 m 的安全观测点，不把布局当视觉结果；
3. 当前门不可见时，在两个高度、三条任务书门道搜索；
4. 已稳定看见但未到旧搜索点时，可通过 hint 重定向到合法门道；
5. 飞机完整 XYZ 到点，并取得连续 3 个不同 image stamp 后才锁存门中心；
6. 先到门前 0.8 m，再执行一次横向/高度受限的有界穿越；
7. 越窗、视觉流超时或障碍失效时 SAFE_HOLD；
8. SAFE_HOLD 的 blocker 连续清除 2 s 才恢复，15 s 不可恢复则 ABORT。

QR 和降落：

- 同一 `qr:<doubao|qianwen|pangu>` 连续出现在 3 个不同图像周期；
- PAD_SEARCH 依次访问 `(15,2)`、`(15,0)`、`(15,-2)`；
- 只接受 `pad:<二维码类别>`，且位置必须在三个候选区之一；
- LAND 前再次检查最新匹配，防止旧结果或区外误报触发降落。

### perception_vision

视觉节点以约 5 Hz 消费最新图像：

- QR 使用 pyzbar，OpenCV 作为回退；
- PAD 使用 YOLO26n ONNX 输出类别、置信度和 bbox；
- 已解码 QR 中心落入 PAD 框时删除该 PAD 候选；
- 用 CameraInfo、安装参数和 MAVROS 位姿把像素投影到地图地面；
- 门环把已知墙段、开口和方环几何投回图像并评分；
- 检查开口内是否有横贯墙段，防止侧墙被识别成另一门道；
- 贴边 PAD 只在完整框历史、高置信度、高重叠和地图连续性满足时短时延续。

### perception_pointcloud

点云管线：

```text
Livox CustomMsg
 -> frame/point_num/pose 检查
 -> NaN/Inf 与距离过滤
 -> 转入 map
 -> CropBox
 -> VoxelGrid
 -> StatisticalOutlierRemoval
 -> 欧氏聚类
 -> 二维圆拟合 / 近场部分弧回退
 -> ObstacleArray
```

独立定时器持续发布障碍消息。输入停流、frame 错误、格式错误、位姿超时或处理异常时
发布 `valid=false`；`valid=true, obstacles=[]` 才表示“可信地没有柱体”。

### planning_avoidance

避障节点以 30 Hz 生成控制：

- 目标产生截断引力，柱体产生距离相关斥力；
- 正对柱体时加入切向绕行和短暂逃逸；
- 目标靠近障碍时对斥力做 GNRON 衰减；
- 近距离使用独立硬安全层，限制朝柱速度和最小净距；
- `CROSS_OBSTACLES` 允许 0.35 s 短时漏检记忆；
- `GATE_ALIGN` 执行有界偏航扫描，`GATE_CROSS` 固定航向并降低速度；
- SAFE_HOLD 使用预测锚定和同 episode 锚点闩锁，避免重入累积漂移。

最终输出 `PositionTarget`，包含位置、前馈速度、yaw 和状态掩码，由 MAVROS 转交 PX4。

### 地图与随机布局

`spawn_random.py` 根据 seed 选择柱区布局并随机生成门、方环、二维码和图片顺序。
默认 `seed=-1` 从系统随机源选择并记录实际 seed，显式传 seed 可复现。首门布局通过
带本轮 `run_id` 的 `/mission_layout/gate1` 原子参数提供，避免复用 ROS Master 时
误读上一轮数据。

## 构建与运行

标准环境是 Ubuntu 20.04 + ROS Noetic，并需要 PX4 SITL、Gazebo Classic、MAVROS、
Livox ROS1 underlay、OpenCV、NumPy、pyzbar、Ultralytics 和 ONNX Runtime。

```bash
cd ~/airhust-task5

source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash

export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
catkin_make -j2
source devel/setup.bash --extend
```

视觉首次运行还需：

```bash
sudo apt-get install -y libzbar0
python3 -m pip install --user -r src/perception_vision/requirements.txt
python3 -m pip install --user -r src/perception_vision/requirements-yolo.txt
```

只启动地图和传感器：

```bash
export DISPLAY=:0
roslaunch airhust_complete_mission mission.launch \
  seed:=42 gui:=false interactive:=false
```

启动完整任务：

```bash
export DISPLAY=:0
roslaunch mission_control bringup.launch \
  seed:=42 gui:=false interactive:=false
```

图形运行使用 `gui:=true`。不传 seed 时生成本轮随机布局；回归时显式 seed。必须等
上一轮 `roslaunch`、Gazebo 和 PX4 完全退出后再启动下一轮，禁止并行 Gazebo。

测试：

```bash
python3 src/mission_control/test/test_state_machine.py
python3 src/mission_control/test/test_evaluation_contract.py
python3 src/planning_avoidance/tests/test_apf_core.py
python3 src/planning_avoidance/tests/test_avoidance_node.py
python3 src/planning_avoidance/tests/test_selfcheck.py

catkin_make run_tests
catkin_test_results
```

也可分别运行：

```bash
catkin_make run_tests_perception_vision
catkin_make run_tests_perception_pointcloud
```

## 当前验收与边界

最终整机候选在 seed 42、7、2026 三个动态布局均到 `DONE`，二维码分别为
`doubao`、`qianwen`、`pangu`；seed 2 原图架次也通过并完成视觉发布链审计。
动态首门、途中 hint、越窗重新对齐、SAFE_HOLD 恢复去抖和第二门错侧保护均有证据。

公开边界：

- 已完成核心三 seed，不宣称 10/10 seed；
- 默认主线是两道门，“门 + 环”双项流程未启用；
- 低空最近柱时 Livox 原生回波可能为 0，点云不能补造障碍；
- 受控固定偏航、固定高度和全部异常注入场景仍需更多专项实验；
- Gazebo 真值只用于离线核对，不进入生产决策。

详细记录：

- [最终验收报告](docs/final-acceptance.md)
- [提交评测就绪度](docs/evaluation-readiness.md)
- [接口契约](docs/interfaces.md)
- [集成验证记录](src/mission_control/docs/validation.md)
- [视觉包](src/perception_vision/README.md)
- [点云包](src/perception_pointcloud/README.md)
- [避障包](src/planning_avoidance/README.md)
- [任务状态机](src/mission_control/README.md)

历史 `cdda418` 的构建、落点和净空数据只作为历史证据，不自动继承到当前代码。

## 协作与扩展

1. 每个功能点使用独立 issue 和短生命周期分支；
2. 分支命名为 `feat/<包名>-<功能>` 或 `fix/<包名>-<问题>`；
3. 只修改对应负责人的包，跨包和共享资产先登记 issue；
4. PR 关联 issue，写明构建、测试和证据等级；
5. CI 通过后 squash 合并，禁止绕过检查；
6. 跨组大文件使用 GitHub Release，并记录 commit、seed、topic、时间窗和 SHA-256。

完整工作规则见 [AGENTS.md](AGENTS.md)，任务拆解见
[docs/task-breakdown.md](docs/task-breakdown.md)。
