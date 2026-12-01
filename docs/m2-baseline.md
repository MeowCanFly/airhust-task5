# M2 仿真与公共数据基线

> 负责人：@HZ7-cat（集成方向）
> 关联 issue：#9。本文记录标准 VM 中实测的传感器契约、公共 rosbag 数据集与已知问题，
> 供点云 / 视觉 / 避障三个方向做离线开发与回归。
> 本文是集成方向维护的基线文档，不是接口契约；接口定义以 `docs/interfaces.md` 为准。

## 1. 仿真环境

- 镜像 / 环境：Ubuntu 20.04 + ROS Noetic + PX4 SITL + Gazebo Classic
- 启动命令：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=<N>
```

- `gui:=false` 走 headless，只启 `gzserver`，避免 `gzclient` 在 VM 里崩溃。
- 每次新开终端须重新 source ROS 并导出 `AIRHUST_PX4_DIR` / `ROS_PACKAGE_PATH` /
  `GAZEBO_*_PATH` / `LD_LIBRARY_PATH`（见根 `AGENTS.md`）。
- `/mission/qr_text` 是随机生成节点发布的二维码真值，**只作测试断言参照**，
  识别与任务控制节点禁止订阅。

## 2. 输入传感器 topic（VM 实测）

| Topic | 消息类型 | frame | 配置频率 | 实测频率 | 状态 |
| --- | --- | --- | --- | --- | --- |
| /usb_cam/image_raw | sensor_msgs/Image | down::camera_link | 30 Hz | 待填（实测约 30 Hz） | 640×480，正常 |
| /usb_cam/camera_info | sensor_msgs/CameraInfo | down::camera_link | 30 Hz | 待填 | 与图像配套 |
| /livox/lidar | livox_ros_driver2/CustomMsg | 待核实（预期 laser_livox） | 10 Hz | 0 Hz | **无数据**，见第 5 节 |
| /livox/imu | sensor_msgs/Imu | imu_base_link | 200 Hz | 待填 | 正常 |
| /mavros/local_position/pose | geometry_msgs/PoseStamped | map | MAVROS 默认 | 待填 | 正常 |
| /mavros/state | mavros_msgs/State | — | MAVROS 默认 | 待填 | 正常 |

相机内参：`fx = fy = 385.360084`，`cx = 320.5`，`cy = 240.5`；
畸变：`[0.01401476, 0.01596416, -0.00489736, 0.00298071, 0.25648364]`。
相机相对 `base_link` 安装位姿 `(0, 0, -0.1, 0, 1.5708, 0)`，朝正下方。
Livox 相对 `base_link` 位于 `(-0.025, 0, 0.13)`。

坐标转换：`x_map ≈ x_world + 9.5`，`y_map ≈ y_world + 4`（Gazebo world 为测试真值）。

填表命令（在仿真运行时）：

```bash
timeout 10s rostopic hz /usb_cam/image_raw
timeout 10s rostopic hz /usb_cam/camera_info
timeout 10s rostopic hz /livox/imu
timeout 10s rostopic hz /mavros/local_position/pose
timeout 10s rostopic hz /mavros/state
rosrun tf tf_echo base_link down::camera_link
rosrun tf tf_echo map base_link
```

## 3. 公共 rosbag 数据集

存放位置：VM 的 `~/datasets/airhust_task5/`（仓库外，禁止提交大文件）。

| 文件 | 大小 | 时长 | seed | 二维码真值 |
| --- | --- | --- | --- | --- |
| seed42.bag | 860 MB | 32.2 s | 42 | doubao |
| seed7.bag | 1.1 GB | 待填 | 7 | qianwen |
| seed2026.bag | 1.3 GB | 待填 | 2026 | 待填 |

录制 topic：

```text
/usb_cam/image_raw  /usb_cam/camera_info  /livox/lidar  /livox/imu
/mavros/local_position/pose  /mavros/state  /mission/qr_text  /tf  /tf_static
```

seed42.bag 实测消息数（9387 条）：

| Topic | 消息数 |
| --- | --- |
| /livox/imu | 6437 |
| /usb_cam/image_raw | 974 |
| /usb_cam/camera_info | 974 |
| /mavros/local_position/pose | 968 |
| /mavros/state | 33 |
| /tf_static | 1 |
| /livox/lidar | 0（无数据） |
| /mission/qr_text | 0（见第 5 节） |
| /tf | 0（见第 5 节） |

数据集核对命令：

```bash
ls -lh ~/datasets/airhust_task5/
rosbag info ~/datasets/airhust_task5/seed42.bag
```

## 4. 布局真值

文件：`~/datasets/airhust_task5/layout_truth.txt`，4 行：

1. seed=42 第一次
2. seed=42 第二次（与第一次逐字符一致，验证可复现）
3. seed=7
4. seed=2026

每行格式：`LAYOUT seed=<N> pillars=[...] doors=[...] ring=(x, y) qr=<内容> pads={...}`。
`doors` 二元组为 `(x, 门型编号)`，门型 0=左 / 1=中 / 2=右；
`pads` 字典为 `{模型名: y 坐标}`，三张图片 x 均为 5.5。

用途：三个方向的离线验证参照——点云对柱子坐标、视觉对二维码与图片位置、
避障对障碍物与碰撞判断。

复现验证（去掉时间戳后比较）：

```bash
a=$(grep -m1 'LAYOUT seed' /tmp/seed42_a.log | sed 's/.*LAYOUT seed/LAYOUT seed/')
b=$(grep -m1 'LAYOUT seed' /tmp/seed42_b.log | sed 's/.*LAYOUT seed/LAYOUT seed/')
c=$(grep -m1 'LAYOUT seed' /tmp/seed7.log | sed 's/.*LAYOUT seed/LAYOUT seed/')
[ "$a" = "$b" ] && echo 'same-seed OK'
[ "$a" != "$c" ] && echo 'diff-seed OK'
```

## 5. 已知问题

- **`/livox/lidar` 无数据**：VM 中 Livox Gazebo 插件只加载了 IMU（`topicName=/livox/imu`），
  lidar 插件未启动，bag 中 0 条消息。点云方向暂时只能用 mock 或自备数据源。
  曾出现插件把 `/livox/lidar` 当节点名导致 `InvalidNodeNameException` 崩溃的情况。
- **`/mission/qr_text` 0 条**：`spawner` 是一次性脚本，发布后进程退出，latch 消息随之消失，
  record 启动时已收不到。二维码真值以 `layout_truth.txt` 的 `qr=` 字段为准。
- **`/tf` 0 条 / `/tf_static` 1 条**：飞机静止悬停，无动态 TF 变化；相机静态外参在
  `/tf_static` 那条消息中。
- **`gzclient` 崩溃**：用 `gui:=false` 规避。

## 6. 门 / 环可观测性与主线选择

> 待补：用下视相机在门区 / 环区上方悬停录图，判断哪个可稳定观测，给出主线选门还是选环的依据。
> 结论确定后同步给视觉负责人 @Citrate657（其门环检测 issue #13 依赖此结论）。

门区参考位姿（Gazebo world 坐标，通过 launch 的 x/y/z 参数设置）：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=42 x:=-1.0 y:=-1.5 z:=1.2
```

环区参考位姿：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=42 x:=0.0 y:=-4.5 z:=1.2
```

判断依据：按 `fx=385`、640×480、高度 1.2 m 估算，画面覆盖约 2.0 m × 1.5 m。
门宽 1 m、环内径 1 m × 0.75 m 都能装下，但环的垂直余量较小。
换 2–3 个 seed 覆盖不同门型，记录每个门 / 环在画面里能稳定看到的最大距离与横向偏差。

**结论（待填）**：

## 7. 视觉模型获取位置

第五关任务书第 4.4 节“模型在……”之后缺路径。已由 @Citrate657 在 #30 解决并随仓库发布：

- 文件：`src/perception_vision/models/pad-yolo26n.onnx`
- 格式：ONNX opset 12，640×640 输入，类别顺序 `doubao`、`pangu`、`qianwen`
- SHA-256：`6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9`
- 用法：`python3 -m pip install -r src/perception_vision/requirements-yolo.txt` 后 `roslaunch perception_vision pad.launch`
- 训练与对照：`src/perception_vision/training/pad/model-comparison.md`
