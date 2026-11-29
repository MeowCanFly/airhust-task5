# 节点接口契约（草案 v0）

> 本文件是四人协作的核心契约，当前为骨架草案，开工后尽快全队确认定稿。
> 任何改动（含 `mission_msgs` 消息定义）必须先开接口评审 issue 通报受影响的包负责人，再提 PR 合入。

## 全局约定

- 坐标系：世界系用 `map`（ENU，与 Gazebo 一致），机体系用 `base_link`。所有 Pose/Point 必须通过 header 或本表注明所在 frame。
- 单位：米、弧度、秒。
- 时间：一律用 `rospy.Time.now()` 填 header.stamp，禁止自造时间戳。
- topic 命名：`/<方向>/<内容>`，全小写下划线。
- 节点间禁止共享 Python 模块或源码常量，只通过下表接口通信。

## Topic 契约（草案）

| Topic | 消息类型 | 发布方 | 订阅方 | 频率 | 语义 |
| --- | --- | --- | --- | --- | --- |
| /pointcloud/obstacles | mission_msgs/ObstacleArray | perception_pointcloud | planning_avoidance | 10 Hz | map 系圆柱障碍列表，供 APF 使用 |
| /vision/recognition | mission_msgs/RecognitionResult | perception_vision | mission_control | 事件触发 | 二维码/图片识别结果 |
| /vision/gate_pose | geometry_msgs/PoseStamped | perception_vision | mission_control | 5 Hz | 门/环中心位姿（map 系），供穿门/穿环 |
| /mission/goal | geometry_msgs/PoseStamped | mission_control | planning_avoidance | 事件触发 | 当前任务目标点（map 系） |
| /mission/state | std_msgs/String | mission_control | 全体 | 1 Hz | 状态机当前状态名 |
| /mavros/setpoint_raw/local | mavros_msgs/PositionTarget | planning_avoidance | mavros | ≥20 Hz | 避障后的控制指令（PX4 要求 >2 Hz） |

飞行状态、位姿等直接订阅 mavros 现有 topic（`/mavros/state`、`/mavros/local_position/pose` 等），不重复造接口。

## 输入 topic（待确认）

- 相机图像：前几关视觉任务使用 /usb_cam/image_raw。第五关 iris_down_cam 的实际 topic 由镜像内 simulation 包定义，首次启动仿真后用 rostopic list 确认，并登记到本表。图像 topic 一律做成 launch arg / rospy 私参，禁止硬编码。
- 深度点云：同上，首次启动后确认 topic 与消息类型（sensor_msgs/PointCloud2）。
- 飞行状态与位姿：/mavros/state、/mavros/local_position/pose。

## 消息定义（草案）

见 `src/mission_msgs/msg/`。当前包含 Obstacle、ObstacleArray、RecognitionResult 三个草案消息，字段以评审定稿为准。

## 独立开发与测试

- 每个方向按上表用 mock publisher 或 rosbag 回放构造输入，独立开发测试，无需等他人模块。
- 建议录制多组不同 seed 的仿真 rosbag（点云、图像、mavros 状态）作为公共测试数据，存放位置由全队约定（仓库外共享盘或 Git LFS，仓库内禁止直接提交大文件）。
- 集成测试由 mission_control 负责人执行：`roslaunch mission_control bringup.launch seed:=<N> gui:=false`，至少覆盖 3 个不同 seed。
- 已知上游问题：mission.launch 的 seed arg 尚未接入 spawn_random.py，随机布局暂不可复现，需集成负责人先修复（见 src/mission_control/AGENTS.md）。

## 接口变更流程

1. 开接口评审 issue（模板 interface-change），写明动机、新契约、受影响的包，@ 相关负责人。
2. 同一个 PR 中修改 `mission_msgs` 与本文件，CODEOWNERS 自动请求 review（仅通知，不阻塞合并）。
3. CI 通过后即可自行 squash 合并，合入后在 issue 里通知受影响方。
4. 各负责人同步更新自己包的实现与 AGENTS.md。
