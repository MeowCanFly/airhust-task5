# 节点接口契约（草案 v0.1）

> 本文件是四人协作的核心契约，当前为骨架草案，开工后尽快全队确认定稿。
> 任何改动（含 `mission_msgs` 消息定义）必须先开接口评审 issue 通报受影响的包负责人，再提 PR 合入。
> 输入 topic 与坐标关系已于 2026-11-30 在标准 VM 实测，任务内部 topic 仍为草案。

## 全局约定

- 控制与任务接口使用 MAVROS `map`（ENU），原点位于起飞点 H，轴向与 Gazebo `world` 基本一致。Gazebo 绝对坐标只用于测试真值。
- 名义转换关系为 `x_map ≈ x_world + 9.5`、`y_map ≈ y_world + 4`。任务书坐标转换为 `x_map ≈ x_task - 0.5`、`y_map ≈ y_task + 4`，z 使用相对起飞点高度。
- 机体系用 `base_link`。原始传感器 frame 见输入表，所有自定义 Pose/Point 必须通过 header 或本表注明所在 frame。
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

## 输入 topic（VM 实测）

| Topic | 消息类型 | 配置频率 | frame 与状态 |
| --- | --- | --- | --- |
| /usb_cam/image_raw | sensor_msgs/Image | 30 Hz | `down::camera_link`，640×480，已收到 CameraInfo |
| /usb_cam/camera_info | sensor_msgs/CameraInfo | 30 Hz | `down::camera_link`，与图像配套 |
| /livox/lidar | livox_ros_driver2/CustomMsg | 10 Hz | publisher 已注册，短时采样未收到消息，可用性待排查 |
| /livox/imu | sensor_msgs/Imu | 200 Hz | `imu_base_link` |
| /mavros/local_position/pose | geometry_msgs/PoseStamped | MAVROS 默认 | `map`，已收到消息 |
| /mavros/state | mavros_msgs/State | MAVROS 默认 | 飞控连接、模式与解锁状态 |

相机实测内参为 `fx = fy = 385.360084`、`cx = 320.5`、`cy = 240.5`，畸变参数为 `[0.01401476, 0.01596416, -0.00489736, 0.00298071, 0.25648364]`。相机相对 `base_link` 的模型安装位姿为 `(0, 0, -0.1, 0, 1.5708, 0)`，朝正下方。

`/livox/lidar` 使用 `CustomMsg`，每个点包含 `offset_time、x、y、z、reflectivity、tag、line`，不是 `sensor_msgs/PointCloud2`。插件源码把点云 frame 设为传感器名 `laser_livox`，实际消息 frame 和 TF 可用性需在收到数据后复核。Livox 模型相对 `base_link` 位于 `(-0.025, 0, 0.13)`。

图像与点云 topic 一律做成 launch arg 或 ROS 参数。点云排查完成前，不得假设 `/livox/lidar` 已有有效数据。

## 消息定义（草案）

见 `src/mission_msgs/msg/`。当前包含 Obstacle、ObstacleArray、RecognitionResult 三个草案消息，字段以评审定稿为准。

## 独立开发与测试

- 每个方向按上表用 mock publisher 或 rosbag 回放构造输入，独立开发测试，无需等他人模块。
- 建议录制多组不同 seed 的仿真 rosbag（点云、图像、mavros 状态）作为公共测试数据，存放位置由全队约定（仓库外共享盘或 Git LFS，仓库内禁止直接提交大文件）。
- 集成测试由 mission_control 负责人执行：`roslaunch mission_control bringup.launch seed:=<N> gui:=false`，至少覆盖 3 个不同 seed。
- 上游 seed 已接入：`mission.launch` 的 `seed` 通过私参传入 `spawn_random.py`，脚本在随机选择前播种；同一 seed 的随机布局可复现。启动方式：`roslaunch mission_control bringup.launch seed:=<N> gui:=false`。
- `/mission/qr_text` 是随机生成节点发布的二维码真值，只允许作为测试断言参照，最终识别和任务控制禁止订阅。

## 接口变更流程

1. 开接口评审 issue（模板 interface-change），写明动机、新契约、受影响的包，@ 相关负责人。
2. 同一个 PR 中修改 `mission_msgs` 与本文件，CODEOWNERS 自动请求 review（仅通知，不阻塞合并）。
3. CI 通过后即可自行 squash 合并，合入后在 issue 里通知受影响方。
4. 各负责人同步更新自己包的实现与 AGENTS.md。
