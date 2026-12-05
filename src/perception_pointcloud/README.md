# perception_pointcloud

第五关柱体感知包。输入 Livox 原始点云，输出 map 系圆柱障碍物；核心代码、节点、mock 和测试均为 C++。

新手先读 [`docs/defense-code-guide.md`](docs/defense-code-guide.md)：从整机链路、逐阶段数据流、
源码调用顺序到 5 分钟答辩稿的完整讲解。历史验收附录见
[`docs/defense-notes.md`](docs/defense-notes.md)。所有文档保持 Markdown 归档。

## 实现

复用第三关 `07_pipeline.cpp` 的 PCL 处理顺序，不引用或依赖原工作区文件：

1. 将 `livox_ros_driver2/CustomMsg` 转为 `pcl::PointXYZI`，过滤非有限点和距离异常点。
2. 使用 MAVROS map 位姿与本包 Livox 外参，通过 Eigen 刚体变换得到 map 点云。
3. 依次执行 `CropBox`、`VoxelGrid`、`StatisticalOutlierRemoval` 和 KdTree 欧氏聚类。
4. 对每个簇检查垂直跨度、直径、半径和圆周残差，以最小二乘圆拟合中心；合并同一柱体的近中心纵向分片，输出底面中心、半径和高度。
   贴柱时回波可能退化为一层水平 Livox 环，近场部分弧允许绕过常规垂直跨度和径向残差门槛，
   但仍要求有足够横向展宽、圆拟合半径在柱体范围内，并取拟合半径与包围半径中的较大值。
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

`mock_scenario` 支持：

| 场景 | 行为与预期 |
| --- | --- |
| `normal` | 地面、区外墙体、两根圆柱和一个 NaN 点；应输出两根完整柱 |
| `empty` | `valid` 点云但没有柱；应输出 `valid=true, obstacles=[]` |
| `invalid` | 12 个全 NaN 点；应输出 `valid=false, obstacles=[]` |
| `near_arc` | 0.8 m 内的单层部分弧；用于验证近场回退和答辩演示 |
| `bad_frame` | 点云 frame 非 `laser_livox`；应失败输出 |
| `malformed` | `point_num` 与数组长度不一致；应失败输出 |
| `stopped` | 发送 `stop_after_scans` 帧后停止点云，位姿继续；超时后应失败输出 |
| `pose_stopped` | 发送 `stop_after_scans` 帧后停止位姿，点云继续；位姿超时后应失败输出 |

示例：

```bash
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=near_arc
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=bad_frame
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=pose_stopped
```

## 测试

```bash
catkin_make run_tests_perception_pointcloud
catkin_test_results build/test_results/perception_pointcloud
```

- `obstacle_extractor_test`：圆柱参数、单侧圆弧、碰撞近距圆柱、近场单环部分弧、远场部分弧拒绝、完整刚体变换、纵向分片合并、相邻柱保留、去噪开关、地面/墙体排除、空帧、无效帧、管线统计和参数校验。
- `pointcloud_node_test`：启动无数据、正常帧、空帧、全无效帧、错误 frame、`point_num` 不一致、点云断流、位姿断流及恢复，检查 frame、stamp、数组内容和有效标志。
- `mock_near_arc_node_test`：真实启动 `pointcloud_node + mock_pointcloud_publisher`，验证 `near_arc` 场景经完整 ROS 链路输出一个近柱。

### 2026-12-01 虚拟机验收

验收代码为 `df5d28a`，工作区为 VM 的 `~/airhust-task5-validation`。日志与统计数据均在仓库外的 `~/airhust_data/pointcloud/validation_df5d28a/`，未提交 bag 或构建产物。

- 完整 `catkin_make` 通过；点云测试为 `21 tests, 0 errors, 0 failures, 0 skipped`。
- mock 实启动检出 `(2,0,0)`、`(4,1,0)` 两根柱，半径约 `0.100 m`、高度 `1.5 m`，输出为 map 系，实测 `9.999 Hz`；seed 不适用，输入类型为 mock。
- 全工作区 `run_tests` 为 `119 tests, 0 errors, 2 failures`，两项均来自未改动的 `perception_vision` QR 等待超时。日志为 `all_rostest.log`、`all_test_results.log` 和 `/home/airhust/.ros/log/rostest-airhust-35858.log`。

### 公共 seed 42 bag

使用 Release `m2-sim-data-v1` 的 `seed42-livox.bag`，SHA-256 为 `abd420617e4abf94b9cdbf1700eab387aee3b39226c955a63f590ad05aafa99e`。该 bag 是出生点静态样本，含 151 帧 Livox、MAVROS 位姿和 TF，仿真时长 15 秒。以下命令的每个终端都需先加载 ROS 和工作区环境：

```bash
# 终端 1
roscore
# 终端 2：先设置仿真时钟，再启动节点
rosparam set use_sim_time true
roslaunch perception_pointcloud pointcloud.launch
# 终端 3：可选，保存输出供离线统计
rosbag record -O ~/airhust_data/pointcloud/pointcloud-output.bag /pointcloud/obstacles
# 终端 4：从 #9 的 Release 下载并校验后回放
rosbag play --clock ~/airhust_data/pointcloud/seed42-livox.bag < /dev/null
```

提交 `df5d28a`、seed `42`、输入类型 `bag` 的本轮回放结果：

| 指标 | 结果 |
| --- | ---: |
| 输出消息 / 实际发布频率 | 151 条 / `10.066 Hz` |
| 有对应新输出的 Livox 时间戳 | `139/151`，其中 138 个有效 |
| 全部输出的有效 / 失效消息 | `148/3`，失效数组均为空，frame 均为 map |
| 可见柱实例召回 | `82.6%`（441/534） |
| 样本中可见柱的唯一检出 | `5/6` |
| 同柱重复实例 / 近距重复对 | `0/0` |
| 中心误差均值 / P95 | `0.1430 m / 0.1913 m` |
| 半径误差均值 | `-0.0187 m` |
| 高度误差均值 | `-0.3564 m` |

“可见”指该帧某柱在水平 0.20 m、高度 0.05–1.65 m 范围内至少有 8 个原始回波。布局真值来自 #9 的 seed 42 world 坐标，再按接口文档的名义 map 偏移换算，因此误差包含 map 标定误差；不能据此宣称 8/8 召回或飞行验收通过。回放调度会改变处理覆盖，前序同算法重复实验出现过 124–139 个匹配时间戳。

原提交 `957ffe5` 在同一 bag 上有 6 个同柱重复实例，最小重复中心距离约 `0.0162 m`。关闭统计去噪或仅增大聚类距离均降低整体召回，未采用；当前默认保留统计去噪并合并近中心分片。

### 2026-12-04 seed 42 移动过柱区回归

使用 #9 的 `seed42-livox-moving.bag`，大小 98,985,360 bytes，SHA-256 为
`0982c752b51e7aa8341c41e5f5cc63e5395808076e0a3f4fc1ca6ed0704addbb`。
主线 `3bdf7e93dea49080099f43b14393371416559d9b` 的 `perception_pointcloud`
与录包时相同（包内最后实质变更为 `53cfbb4`）。回放必须排除录包内已有障碍输出：

```bash
rosparam set use_sim_time true
roslaunch perception_pointcloud pointcloud.launch
rosbag record -O moving-output.bag /pointcloud/obstacles
rosbag play seed42-livox-moving.bag --clock --rate 1.0 \
  --topics /livox/lidar /livox/imu /mavros/local_position/pose \
  /mavros/state /tf /tf_static
```

两次同口径实时回放结果：

| 指标 | r2 | r3 |
| --- | ---: | ---: |
| 可见柱实例召回（端到端） | `67.8%`（1073/1583） | `66.7%`（1056/1583） |
| 仅有效输出帧条件召回 | `71.15%`（1073/1508） | `71.35%`（1056/1480） |
| 中心误差 P95 | `0.1997 m` | `0.2000 m` |
| 同柱重复实例 / 近距重复对 | `0/0` | `0/0` |
| 有对应新 stamp 输出的 Livox 帧 | `304/323` | `298/323` |
| Livox 频率（仿真 / 墙钟） | `10.000 / 10.018 Hz` | `10.000 / 10.020 Hz` |
| 输出发布频率（仿真 / 墙钟） | `10.064 / 9.998 Hz` | `10.064 / 9.997 Hz` |
| 最大新扫描输出间隔（仿真 / 墙钟） | `0.206 / 0.215 s` | `0.510 / 0.198 s` |

录包内原输出在相同真值和口径下召回 `53.0%`（839/1583），因此本轮未发现代码回归。
两轮在仿真 `15.960–17.960 s` 均为最差片段；`16.360 s` 都只匹配 3/8 根可见柱。
实时回放仍可能因单槽 Livox 回调覆盖而少处理扫描：r3 在
`12.255000–12.765431 s` 出现 `0.510431 s` 新扫描缺口，节点按 0.4 s 输入超时
发布 `valid=false, obstacles=[]`，随后恢复有效输出。该现象属于回放吞吐风险，
不是相对录包原输出的算法回归。

评分口径、逐帧时间戳和两轮日志见
[#9 交接](https://github.com/MeowCanFly/airhust-task5/issues/9#issuecomment-7416820297)。
VM 产物位于 `~/airhust_data/pointcloud/issue9_moving_3bdf7e93d/`。本回放不代表默认
headless 启动已经修复；默认 Livox 冷启动、首帧延迟和移动柱区验收仍由 #46 跟踪，
待集成组落实 `<always_on>true</always_on>` 后执行。

### 实时 Gazebo 静态验收

在 VM 中使用 `~/airhust-task5` 启动上游地图，使用 `~/airhust-task5-validation` 运行本包节点。为解决 headless 模式下 Livox 插件不发布的问题，本轮通过仓库外目录 `~/livox_debug_models/livox_mid360` 覆盖模型，仅增加 `<always_on>true</always_on>`，未修改共享地图包。

提交 `df5d28a`、seed `42`、输入类型 `live_gazebo` 的结果：

| 指标 | 结果 |
| --- | ---: |
| Livox 输入 / 实际输入频率 | 119 帧 / `9.997 Hz` |
| 障碍输出 / 实际发布频率 | 118 条 / `9.999 Hz` |
| 有对应新输出的 Livox 时间戳 | `89/119`，均有效 |
| 可见柱实例召回 | `60.5%`（366/605） |
| 样本中可见柱的唯一检出 | `6/7` |
| 同柱重复实例 / 近距重复对 | `0/0` |
| 中心误差均值 / P95 | `0.1299 m / 0.1704 m` |
| 半径误差均值 | `-0.0161 m` |
| 高度误差均值 | `-0.2796 m` |

本轮真值仅用于仓库外离线评估，来自 `/gazebo/model_states`；节点本身只使用 Livox 和 MAVROS 位姿。实时验收只覆盖出生点静态场景，不是飞行闭环或完整任务通过。日志、输出 bag 和统计位于 `~/airhust_data/pointcloud/validation_df5d28a/live_gazebo_final/`。此前启动失败及 `rosrun` 查找失败的日志保留在同级的 `live_gazebo*` 目录，不计为算法失败。

## 参数

默认值集中在 `config/pointcloud.yaml`，launch 的 `cloud_topic`、`pose_topic`、`output_topic` 参数可覆盖输入输出 topic。

- `sensor_xyz`、`sensor_rpy`：Livox 相对 `base_link` 的外参，默认取接口文档的 `(-0.025, 0, 0.13)` 和零旋转。
- `sensor_frame=laser_livox`：公开 Livox bag 与 mock 均已核对的输入 frame；置空可关闭 frame 检查。
- `input_timeout=0.40`、`pose_timeout=0.50`：在下游 0.5 s 障碍物超时前主动失效。
- `min_range=0.05`、`max_range=25.0`：近距离下限只用于排除零距离和自回收点。不要恢复到
  `0.25`，该值会在机体贴柱时将碰撞邻域内的柱面回波全部过滤掉。节点日志会按
  `input → finite → range → ROI → voxel → denoised → clusters` 输出各阶段点数。
- `roi_*`、`ground_z`：map 系柱区和地面高度，不使用 world/map 固定平移代替位姿变换。
- `voxel_leaf_size=0.03`：比第三关示例更细，避免半径 0.1 m 的柱子被过度降采样。
- `denoise_enabled=true`：默认启用统计去噪；仅用于对照实验时可关闭。
- `cluster_tolerance`、`min_cluster_points`、`min/max_radius`、`min/max_height`：聚类与圆柱筛选阈值。
- `duplicate_center_distance=0.30`：合并中心距离不超过该值的圆柱分片，高度取较大值，其余参数按点数加权；设为 0 可关闭合并。
- `near_field_radius=0.80`、`near_min_xy_span=0.05`：只对传感器近距离内、横向展宽足够的
  单层部分弧启用受限回退，避免把远处稀疏墙面或单点噪声当作柱子。
