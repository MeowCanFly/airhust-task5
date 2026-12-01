# perception_pointcloud

第五关柱体感知包。输入 Livox 原始点云，输出 map 系圆柱障碍物；核心代码、节点、mock 和测试均为 C++。

## 实现

复用第三关 `07_pipeline.cpp` 的 PCL 处理顺序，不引用或依赖原工作区文件：

1. 将 `livox_ros_driver2/CustomMsg` 转为 `pcl::PointXYZI`，过滤非有限点和距离异常点。
2. 使用 MAVROS map 位姿与本包 Livox 外参，通过 Eigen 刚体变换得到 map 点云。
3. 依次执行 `CropBox`、`VoxelGrid`、`StatisticalOutlierRemoval` 和 KdTree 欧氏聚类。
4. 对每个簇检查垂直跨度、直径、半径和圆周残差，以最小二乘圆拟合中心；合并同一柱体的近中心纵向分片，输出底面中心、半径和高度。
5. 独立 10 Hz 定时器持续发布结果。正常空帧为 `valid=true, obstacles=[]`；启动无输入、输入断流、位姿异常、全无效点或处理异常均为 `valid=false, obstacles=[]`。

地面通过高度和柱区 ROI 过滤，墙体、门、环及视觉区通过 ROI 和形状约束排除。节点不订阅 `/gazebo/model_states`、`/mission/qr_text` 等测试真值。

## 构建与启动

在仓库根目录按根 `AGENTS.md` 配好 ROS、PX4 和 Livox 环境后：

```bash
catkin_make
source devel/setup.bash --extend
roslaunch perception_pointcloud pointcloud.launch
```

C++ target 和可执行文件统一命名为 `pointcloud_node`。集成端应 include 本包 `pointcloud.launch`，由该 launch 加载参数并启动节点。

## Mock

```bash
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=normal
rostopic echo /pointcloud/obstacles
```

`mock_scenario` 支持 `normal`、`empty`、`invalid`、`stopped`。正常场景包含地面、区外墙体、两根圆柱和一个混入的 NaN 点，并以带 yaw 的 MAVROS 位姿验证坐标变换。`stopped` 在 10 帧后停止点云、继续发送位姿，可检查断流失效和恢复行为。

## 测试

```bash
catkin_make run_tests_perception_pointcloud
catkin_test_results
```

- `obstacle_extractor_test`：圆柱参数、单侧圆弧、完整刚体变换、地面/墙体排除、空帧、无效帧和参数校验。
- `pointcloud_node_test`：启动无数据、正常帧、空帧、全无效帧、断流和恢复，检查 frame、stamp、数组内容和有效标志。

仓库没有公共 rosbag，mock 结果不能替代真实传感器验收。拿到 rosbag 后应在仓库外回放，统计 8 根柱子的召回数量、中心误差和输出频率，再据实调整参数。

### 2026-11-30 虚拟机验证

在 Ubuntu 20.04 + ROS Noetic 虚拟机新建独立 `~/airhust-task5` 工作区，完成以下验证：

- 完整 `catkin_make` 通过。
- `catkin_make run_tests_perception_pointcloud` 通过；`catkin_test_results` 汇总为 `15 tests, 0 errors, 0 failures, 0 skipped`。
- 正常 mock 通过实际 launch 启动，检测到 `(2,0,0)`、`(4,1,0)` 两根柱子，半径约 `0.100 m`、高度 `1.5 m`。
- `rostopic hz /pointcloud/obstacles` 实测平均 `10.000 Hz`，56 帧窗口的最小/最大周期为 `0.099/0.101 s`。

本次未启动 Gazebo，也未进行真实 Livox rosbag 的 8 柱召回率和中心误差验收。

## 参数

默认值集中在 `config/pointcloud.yaml`，launch 的 `cloud_topic`、`pose_topic`、`output_topic` 参数可覆盖输入输出 topic。

- `sensor_xyz`、`sensor_rpy`：Livox 相对 `base_link` 的外参，默认取接口文档的 `(-0.025, 0, 0.13)` 和零旋转。
- `sensor_frame=laser_livox`：公开 Livox bag 与 mock 均已核对的输入 frame；置空可关闭 frame 检查。
- `input_timeout=0.40`、`pose_timeout=0.50`：在下游 0.5 s 障碍物超时前主动失效。
- `roi_*`、`ground_z`：map 系柱区和地面高度，不使用 world/map 固定平移代替位姿变换。
- `voxel_leaf_size=0.03`：比第三关示例更细，避免半径 0.1 m 的柱子被过度降采样。
- `denoise_enabled=true`：默认启用统计去噪；仅用于对照实验时可关闭。
- `cluster_tolerance`、`min_cluster_points`、`min/max_radius`、`min/max_height`：聚类与圆柱筛选阈值。
- `duplicate_center_distance=0.30`：合并中心距离不超过该值的圆柱分片，高度取较大值，其余参数按点数加权；设为 0 可关闭合并。

实际 Livox 在接口采样时只有 publisher、没有收到消息，因此真实 frame、外参和检测参数仍需用 rosbag/仿真复核。
