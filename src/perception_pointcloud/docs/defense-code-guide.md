# perception_pointcloud 答辩与代码讲解手册

> 面向第一次接触 ROS、PCL 和本项目点云代码的队友。
>
> 本文是 Markdown 归档，不生成 Word/PDF。任务书 PDF 只读，接口以
> `docs/interfaces.md` 为准。历史详细验收数据见
> [`defense-notes.md`](defense-notes.md)。

## 0. 先用三句话说明这个模块

1. 点云模块把 Livox 激光雷达的一帧原始回波变成“当前有哪些柱子、每根柱子的中心在哪里、半径和高度是多少”。
2. 结果发布为 `/pointcloud/obstacles`，里面使用 `mission_msgs/ObstacleArray`，坐标统一为 MAVROS `map`。
3. 避障节点只负责使用这份列表；点云节点不能直接控制飞机，也不能用 Gazebo 真值代替传感器。

## 1. 模块在整机链路中的位置

```text
Livox / Gazebo
  ├─ /livox/lidar : livox_ros_driver2/CustomMsg
  └─ /mavros/local_position/pose : geometry_msgs/PoseStamped
                         │
                         ▼
                perception_pointcloud
                CustomMsg -> 柱体列表
                         │
                         ▼
          /pointcloud/obstacles
          mission_msgs/ObstacleArray
                         │
                         ▼
                 planning_avoidance
                 APF / 安全悬停
                         │
                         ▼
           /mavros/setpoint_raw/local
                         │
                         ▼
                    MAVROS / PX4
```

职责边界：

- `perception_pointcloud`：点云输入、坐标变换、柱体提取、`ObstacleArray` 有效性。
- `planning_avoidance`：人工势场、避障、近距制动和 setpoint 发布。
- `mission_control`：任务状态、目标点、模式切换和安全恢复。
- Gazebo、`/gazebo/model_states`、`/mission/qr_text` 只是测试真值，生产节点不得订阅。

## 2. 从 Livox 到 ObstacleArray 的完整数据流

### 2.1 第一层：ROS 输入

节点订阅两个输入：

| Topic | 类型 | 作用 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 每个点包含 `x/y/z/reflectivity/offset_time/line/tag` |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 给出 `map -> base_link` 的位置与四元数 |

`CustomMsg` 不是常见的 `sensor_msgs/PointCloud2`。不能直接把 `CustomMsg` 交给
`pcl::fromROSMsg`，代码必须逐点转换：

```cpp
pcl::PointXYZI point;
point.x = source.x;
point.y = source.y;
point.z = source.z;
point.intensity = source.reflectivity;
cloud.push_back(point);
```

节点先检查：

- frame 是否为配置的 `laser_livox`；
- `point_num` 是否等于 `points.size()`；
- 点数是否超过 `max_input_points`；
- 是否有可用的 MAVROS map 位姿；
- 点云时间与位姿时间是否足够接近。

任何一项失败，都不进入聚类，直接发布 `valid=false, obstacles=[]`。

### 2.2 第二层：统一到 map 坐标系

最终障碍必须是 MAVROS `map` 坐标，因为避障目标和墙体也都在 `map`。

变换关系：

```text
T_map_sensor = T_map_base × T_base_sensor
```

- `T_map_base`：来自 `/mavros/local_position/pose`。
- `T_base_sensor`：来自本包参数 `sensor_xyz`、`sensor_rpy`。
- 当前 Livox 名义安装位置：`(-0.025, 0, 0.13)`，旋转为零。

通俗理解：

1. 先把雷达点从“相对雷达自己的坐标”挪到“相对飞机中心”。
2. 再按飞机当前的位置和姿态转到场地地图。
3. 从此模块输出的 `x/y/z` 全部是 `map`，不是 `world`，也不是传感器局部坐标。

### 2.3 第三层：PCL 提取管线

```text
CustomMsg
  -> 非有限点过滤
  -> 最小/最大距离过滤
  -> map 刚体变换
  -> 柱区 CropBox
  -> VoxelGrid 降采样
  -> StatisticalOutlierRemoval 去噪
  -> KdTree 欧氏聚类
  -> 每簇形状筛选
  -> 最小二乘圆拟合
  -> 近中心分片合并
  -> vector<Cylinder>
```

### 2.4 第四层：ROS 发布

`cloudCallback()` 只更新“最新一帧结果”：

```text
cloudCallback()
  -> mapFromSensor(scan_stamp)
  -> ObstacleExtractor::extract()
  -> latest_output_
  -> last_received_at_
```

独立定时器按 `publish_rate` 发布：

```text
publishCallback()
  -> 复制 latest_output_
  -> 检查 Livox 输入是否超时
  -> 超时则改为 valid=false
  -> /pointcloud/obstacles.publish()
```

为什么要独立定时器而不是“每来一帧点云才发一次”？

- 下游需要稳定的 10 Hz 输入。
- 输入停止后仍必须持续发送 `valid=false`，不能让最后一条旧障碍一直看起来有效。

## 3. 源码结构、类职责和调用顺序

### 3.1 `include/perception_pointcloud/obstacle_extractor.h`

定义算法的公共数据结构：

- `ExtractorParams`：所有算法阈值和默认值。
- `Cylinder`：一根柱体的结果，包含底面中心、半径、高度和点数。
- `ExtractionStats`：逐阶段点数，方便定位漏在哪个步骤。
- `ObstacleExtractor`：纯算法接口，不依赖 ROS 回调。

重要方法：

```cpp
bool validate(std::string& error) const;
bool extract(const Cloud& sensor_cloud,
             const Eigen::Affine3f& map_from_sensor,
             std::vector<Cylinder>& obstacles,
             std::string& error,
             ExtractionStats* stats = nullptr) const;
```

算法层不知道 `/livox/lidar` 的名字，也不知道 ROS message 怎么订阅。这样便于单测。

### 3.2 `src/obstacle_extractor.cpp`

主要顺序：

1. `ObstacleExtractor::validate()`
   - 检查 ROI、范围、聚类、柱体半径、近场回退等参数是否矛盾。
2. `ObstacleExtractor::extract()`
   - 清空旧结果和错误；
   - 建 `ExtractionStats`；
   - 非有限点计数；
   - 距离过滤；
   - `pcl::transformPointCloud()`；
   - `pcl::CropBox`；
   - `pcl::VoxelGrid`；
   - `pcl::StatisticalOutlierRemoval`；
   - `pcl::EuclideanClusterExtraction`；
   - 逐簇计算包围盒、垂直跨度、传感器距离；
   - `fitCircle()` 拟合中心与半径；
   - 近场部分弧回退；
   - 高度过滤、去重、排序。
3. `fitCircle()`
   - 用最小二乘圆方程求二维中心和半径；
   - 再计算每点到拟合圆边缘的误差，取中位数作为稳健残差。

关键异常语义：

- 输入云为空：允许，返回“有效但无柱”。
- 输入非空但全部是 NaN/Inf：失败，`valid=false`。
- 有点但全部少于 `min_range`：目前属于“有效空结果”，因为没有进入柱区的有效回波。
- 点数超限、变换含非有限值、处理抛异常：失败关闭。

### 3.3 `src/pointcloud_node.cpp`

核心类：`PointcloudNode`。

初始化和调用顺序：

```text
main()
  -> ros::init("perception_pointcloud")
  -> PointcloudNode(...)
       -> loadParameters()
       -> ObstacleExtractor(...)
       -> advertise /pointcloud/obstacles
       -> subscribe pose
       -> subscribe Livox
       -> create publish timer
  -> AsyncSpinner
  -> ros::waitForShutdown()
```

回调顺序：

```text
poseCallback()
  -> 保存最新 map pose

cloudCallback()
  -> 读取 received_at 和 scan stamp
  -> 校验 frame / point_num / 点数
  -> mapFromSensor(scan stamp)
  -> CustomMsg -> PCL
  -> extract()
  -> 填充 latest_output_
  -> 更新 last_received_at_

publishCallback()
  -> latest_output_
  -> 无输入或输入超时 -> invalidOutput(now)
  -> publish
```

线程安全：

- pose、最新结果和接收时间由 `std::mutex` 保护。
- `AsyncSpinner` 允许订阅回调和定时器并发。
- 发布时先复制最新结果，减少持锁时间。

### 3.4 `src/mock_pointcloud_publisher.cpp`

用途：不启动 Gazebo，只向 ROS 发布可预测的点云和位姿。

支持的 `mock_scenario`：

| 场景 | 用途 |
| --- | --- |
| `normal` | 正常两根柱、地面、区外墙体和一个 NaN 点 |
| `empty` | 正常空点云，预期 `valid=true, obstacles=[]` |
| `invalid` | 全是 NaN，预期 `valid=false` |
| `near_arc` | 0.8 m 内窄竖跨部分弧，演示近场回退 |
| `bad_frame` | 错误 frame，预期失败关闭 |
| `malformed` | `point_num` 与点数不一致，预期失败关闭 |
| `stopped` | 点云停发、位姿继续，预期输入超时 |
| `pose_stopped` | 点云继续、位姿停发，预期位姿超时 |

### 3.5 测试文件

- `test/obstacle_extractor_test.cpp`
  - 纯 PCL 算法，不依赖 ROS 回调。
  - 覆盖圆柱、单侧弧、近场单层弧、远场拒绝、变换、分片合并、去重、空帧、无效帧和参数校验。
- `test/pointcloud_node_test.cpp`
  - 通过真实 ROS topic 驱动节点。
  - 覆盖正常、空、无效、错误 frame、畸形 `point_num`、点云超时、位姿超时及恢复。
- `test/mock_near_arc_test.cpp` 和 `test/mock_near_arc_node.test`
  - 同时启动节点与 mock publisher；
  - 验证 `near_arc` 经过完整 ROS 传输后输出一个近柱。

## 4. 各算法的通俗解释

### 4.1 CropBox：只保留柱区

飞机地图里还有墙、门、环、二维码和图片。柱体只可能出现在配置的 ROI 中，所以先切一个三维盒子：

```text
x ∈ [0.5, 6.5]
y ∈ [-1.9, 3.9]
z ∈ [ground_z + 0.05, ground_z + 1.65]
```

好处：

- 减少后续计算量；
- 避免把墙、门、地面图片当柱；
- 参数错了会直接把真柱切掉，因此 ROI 必须和地图坐标一致。

### 4.2 VoxelGrid：把稠密点变稀

把空间划分成边长 `voxel_leaf_size=0.03 m` 的小方格，每个方格只保留一个代表点。

通俗理解：

- 使用更小的体素：保留细节，但计算更慢；
- 使用更大的体素：计算更快，但半径很小的柱子可能被抹掉；
- 当前 `0.03 m` 是为半径约 `0.1 m` 的柱子折中选出的。

### 4.3 StatisticalOutlierRemoval：删除落单点

对每个点找最近的 `sor_mean_k=12` 个点，计算平均邻距：

- 正常柱面点周围应当有邻居；
- 漂浮的单点距其他点很远；
- 超过“全局均值 + `sor_stddev` 倍标准差”的点被删除。

风险：

- 去噪太强会删掉近场少见的真实回波；
- 去噪太弱会留下噪点簇；
- 代码仅在点数足够时使用去噪，关闭时由 `denoise_enabled=false` 控制。

### 4.4 KdTree + 欧氏聚类：把相邻点分到一组

KdTree 用来加速“附近还有哪些点”的查询。

欧氏聚类规则：

- 两点三维距离不超过 `cluster_tolerance=0.22 m`，就认为相邻；
- 相邻关系连成一组；
- 点数至少 `min_cluster_points=8`；
- 点数最多 `max_input_points`。

一组点通常对应一根柱子的可见表面。

### 4.5 形状筛选：先证明它像柱子

每个簇必须满足：

- 垂直跨度至少 `min_vertical_span=0.30 m`；
- 水平包围盒宽高不超过 `max_cluster_diameter=0.70 m`；
- 拟合半径在 `[min_radius=0.04, max_radius=0.25]`；
- 拟合圆边缘误差中位数不超过 `max_radial_error=0.05 m`；
- 柱高在 `[min_height=0.40, max_height=1.80]`；
- 拟合中心仍在柱区 ROI 内。

### 4.6 最小二乘圆拟合

把每个柱面点投影到二维 `x-y`：

```text
2cx·x + 2cy·y + k = x² + y²
```

用最小二乘解出 `cx/cy`，再算出半径：

```text
r = sqrt(k + cx² + cy²)
```

最后计算所有点到圆周的距离，取中位数，抵抗少量异常点。

### 4.7 近场部分弧

正常柱在远处能看到较高的竖直面，所以垂直跨度容易超过 `0.30 m`。

但当飞机贴得很近，Livox 可能只打到一层水平环或近顶边缘：

- 垂直跨度可能只有几厘米；
- 可见弧太短，圆拟合残差会被放大；
- 如果全局降低门限，远处普通噪声也会变成假柱。

因此只在以下条件都满足时启用受限回退：

- 簇离传感器不超过 `near_field_radius=0.80 m`；
- 水平跨度至少 `near_min_xy_span=0.05 m`；
- 仍然能拟合出允许范围内的半径；
- ROI、最大直径等安全检查仍通过；
- 输出半径取“拟合半径”和“包围半径”中的较大值，偏保守。

### 4.8 去重和高度

同一根柱子的点可能被分成两三段：

- 中心距离不超过 `duplicate_center_distance=0.30 m` 时合并；
- 圆心、半径按点数加权；
- 高度取较大的值；
- 最后按 `x/y` 排序，方便日志稳定。

## 5. 坐标、时间和 valid 语义

### 5.1 坐标系

| 坐标 | 含义 |
| --- | --- |
| Livox 传感器坐标 | `/livox/lidar` 原始点的 header frame，当前为 `laser_livox` |
| `base_link` | 飞机机体系 |
| `map` | 任务和避障统一使用的 ENU 地图，原点在起飞点 H |
| Gazebo `world` | 仅测试真值，生产节点不用 |

名义转换：

```text
x_map ≈ x_world + 9.5
y_map ≈ y_world + 4.0
```

真实运行必须以 MAVROS pose 和外参计算，不能写死 `+9.5/+4.0` 替代。

### 5.2 时间戳

- 正常输出 `header.stamp` 使用对应 Livox 扫描的 timestamp。
- 如果输入 timestamp 为 0，节点用接收时刻替换并告警。
- pose 与 scan 的时间差超过 `pose_timeout=0.50 s`，该扫描失败。
- 最新点云距接收时刻超过 `input_timeout=0.40 s`，定时发布器发 `valid=false`。
- 输入超时时的失效消息使用“当前 ROS 时间”，避免下游把旧扫描 stamp 当成新数据。

### 5.3 `valid` 必须这样理解

| 输出 | 含义 | 下游行为 |
| --- | --- | --- |
| `valid=true, obstacles=[...]` | 当前处理成功，发现柱子 | 避障使用这些障碍 |
| `valid=true, obstacles=[]` | 当前处理成功，没有发现柱子 | 正常避障，不应自动悬停 |
| `valid=false, obstacles=[]` | 输入/位姿/消息/处理失败 | 障碍数据不可信，避障进入安全保持 |

最重要的答辩句：

**“空列表”不是错误，“valid=false”才是错误。**

## 6. 关键 ROS 参数、默认值和调参后果

### 6.1 接口和传感器参数

| 参数 | 默认值 | 后果 |
| --- | ---: | --- |
| `cloud_topic` | `/livox/lidar` | 输入点云话题 |
| `pose_topic` | `/mavros/local_position/pose` | 位姿话题 |
| `output_topic` | `/pointcloud/obstacles` | 障碍输出话题 |
| `map_frame` | `map` | 所有自定义数组的 frame |
| `sensor_frame` | `laser_livox` | 只接受该 frame；设空会关闭检查 |
| `sensor_xyz` | `[-0.025, 0, 0.13]` | 雷达相对机体的位置外参；错则所有障碍整体偏位 |
| `sensor_rpy` | `[0, 0, 0]` | 雷达相对机体旋转；错则点云旋转 |
| `publish_rate` | `10.0 Hz` | 输出频率；太低会触发下游超时 |
| `input_timeout` | `0.40 s` | 点云停发后多久改为无效；应短于下游 0.5 s |
| `pose_timeout` | `0.50 s` | pose 与 scan 最大允许时间差 |
| `max_input_points` | `250000` | 单帧最大点数，防异常大消息 |

### 6.2 ROI、范围和高度

| 参数 | 默认值 | 后果 |
| --- | ---: | --- |
| `roi_x_min/max` | `0.5 / 6.5 m` | 柱区 x 范围；改错会漏柱或吞入墙 |
| `roi_y_min/max` | `-1.9 / 3.9 m` | 柱区 y 范围 |
| `ground_z` | `0.0 m` | 地图中地面高度 |
| `min_point_height` | `0.05 m` | 排除贴地点和地面噪声 |
| `max_point_height` | `1.65 m` | ROI 裁剪上界 |
| `min_range` | `0.05 m` | 过滤零距离/自回收点；旧值 0.25 会丢近柱 |
| `max_range` | `25.0 m` | 过滤离谱远点 |

### 6.3 降采样、去噪和聚类

| 参数 | 默认值 | 后果 |
| --- | ---: | --- |
| `voxel_leaf_size` | `0.03 m` | 越大越快但越容易丢失小柱细节 |
| `denoise_enabled` | `true` | 开/关统计去噪 |
| `sor_mean_k` | `12` | 估算平均邻距所用的邻居数 |
| `sor_stddev` | `1.0` | 越小去噪越强，越大保留越多 |
| `cluster_tolerance` | `0.22 m` | 越大越容易把相近柱或碎片合成一个簇 |
| `duplicate_center_distance` | `0.30 m` | 越小越不易误合并相邻柱 |
| `min_cluster_points` | `8` | 太少会把噪声当柱，太多会漏稀疏回波 |

### 6.4 柱体形状

| 参数 | 默认值 | 后果 |
| --- | ---: | --- |
| `min_vertical_span` | `0.30 m` | 远处正常柱要求；过高会拒绝近顶单一环 |
| `min_height` | `0.40 m` | 太矮的簇不是目标柱 |
| `max_height` | `1.80 m` | 防异常高物体 |
| `min_radius` | `0.04 m` | 过滤过细结构 |
| `max_radius` | `0.25 m` | 防把大墙块拟合成柱 |
| `max_cluster_diameter` | `0.70 m` | 限制一个簇的横向范围 |
| `max_radial_error` | `0.05 m` | 越小越严格，太小会拒绝近场短弧 |
| `near_field_radius` | `0.80 m` | 只有近场簇可进入部分弧回退；0 表示关闭回退 |
| `near_min_xy_span` | `0.05 m` | 防止单点或直线被近场回退接受 |

调参原则：

1. 先看 `ExtractionStats` 中点数在哪一阶段掉光。
2. 一次只改一个阈值。
3. 同时跑正常帧、空帧、近场正例和远场负例。
4. 不以单帧通过为正例；必须保留完整 bag 的连续输出和误检统计。

## 7. 已验证指标和证据

### 7.1 构建和自动测试

- 点云 VM：`catkin_make run_tests_perception_pointcloud`，30 tests / 0 failures。
- `obstacle_extractor_test`：12/12。
- `pointcloud_node_test`：通过。
- `mock_near_arc_node_test`：通过。
- Noetic CI：全工作区 244 tests / 0 failures。

实际 mock：

- `near_arc`：输出 1 个近柱，中心约 `(0.596, 0)`，半径 `0.103 m`，高度 `1.37 m`。
- `bad_frame`：`valid=false`，日志说明 frame 非 `laser_livox`。
- `malformed`：`valid=false`，日志说明 `point_num` 不匹配。
- `pose_stopped`：起初有效，pose 超时后转为 `valid=false`。

### 7.2 Release 数据

| 数据 | SHA-256 | 用途 |
| --- | --- | --- |
| `seed42-livox.bag` | `abd420617e4abf94b9cdbf1700eab387aee3b39226c955a63f590ad05aafa99e` | 出生点静态点云 |
| `seed42-livox-moving.bag` | `0982c752b51e7aa8341c41e5f5cc63e5395808076e0a3f4fc1ca6ed0704addbb` | 移动过柱区 |
| `seed42-full-pass-raw-livox-4e5bef1-20261205.tar.gz` | `2b3eeed1e2c51b000cab01411360ce3192f18f75c3b3dda16753ad26cca74da2` | 原始 Livox + 整机遥测 |

下载与 SHA-256 细节见 `src/perception_pointcloud/README.md` 和 issue #80。

### 7.3 历史验收结果

- 静态 bag：中心误差均值 `0.1430 m`，P95 `0.1913 m`。
- 移动 bag 两轮：可见柱端到端召回约 `67%`，中心误差 P95 约 `0.20 m`。
- 实时静态 Gazebo：输入约 `9.997 Hz`，输出约 `9.999 Hz`，中心误差 P95 `0.1704 m`。
- 近场旧 4e5 包：pillar_6 输出窗 `22.191–23.375 s`、`23.683–24.572 s`；缺口 `0.308 s`，小于避障 0.35 s 记忆。
- 4efe8 包：最近 pillar_6 在 `22.490 s`，pose `(2.0777,-0.1049,1.2995)`，中心距 `0.2258 m`；但 `22.518 s` 原始 Livox 在柱心 0.5 m 内无回波，最近回波距轴 `1.957 m`。
- 任务级三 seed 通过和具体 SHA 以
  `src/mission_control/docs/validation.md` 为唯一当前口径；任务级通过不能替代 #80 的近距安全层触发证据。

这里必须区分两句话：

- **“点云算法在存在可见回波的 bag 上可以输出近柱”已经验证。**
- **“最新 4efe8 架次在最近点仍有回波并触发硬制动”没有验证，因为原始输入本身没有回波。**

## 8. 失败模式排查表

| 现象 | 优先看什么 | 常见原因 |
| --- | --- | --- |
| 启动后一直 `valid=false` | node 日志 | 没收到点云、pose 未启动、master 不同 |
| 点数从 `24000` 变 0 | `finite_points` | `NaN`、消息格式、frame 检查 |
| range 点很少 | `range_points` | `min_range/max_range`、雷达自回收、传感器数据问题 |
| ROI 为 0 | `roi_points` | ROI 坐标或 map 变换错 |
| voxel/denoise 后不足 8 | 后续计数 | 体素太大、去噪太强、目标太远或点太稀 |
| 有 clusters 但 0 柱 | 形状参数 | 垂直跨度、半径、残差、高度、直线簇 |
| 输出位置整体偏 | 外参和位姿 | `sensor_xyz/sensor_rpy`、MAVROS pose frame |
| 出现重复柱 | 去重日志/结果 | `duplicate_center_distance` 太小或碎片未合并 |
| 静默断流 | publish timeout | 回调耗时、单槽队列覆盖、扫描时间间隔 |
| 近柱完全无回波 | 原始 Livox | 传感器盲区/视角/轨迹问题，聚类无法修复 |

## 9. 12 个可直接背的答辩问答

### Q1：点云模块的输入输出是什么？

输入 `/livox/lidar` 和 MAVROS map pose；输出 `/pointcloud/obstacles`，类型
`mission_msgs/ObstacleArray`，频率 10 Hz。

### Q2：为什么不用 `sensor_msgs/PointCloud2`？

仿真 Livox 发布的是 `livox_ros_driver2/CustomMsg`，包含自定义点结构和时间信息，所以代码逐点转成 PCL。

### Q3：为什么先转到 map？

避障目标、墙体、门和任务状态都用 map。统一坐标才能计算正确距离和速度。

### Q4：为什么设置柱区 ROI？

环境中还有墙、门、环和图片。ROI 先排除非柱区域，降低误检和计算量。

### Q5：VoxelGrid 做什么？

用 0.03 m 小立方体降采样，在保留柱形的同时降低点数。体素太大会丢失 0.1 m 半径柱细节。

### Q6：为什么聚类后还要圆拟合？

欧氏聚类只说明点相邻，不代表形状是圆柱。圆拟合和半径/残差/高度共同确认。

### Q7：`valid=true, obstacles=[]` 是什么？

是正常“当前没有柱”的结果。输入和算法都正常，下游可以继续飞。

### Q8：什么时候才是 `valid=false`？

没有输入、输入超时、pose 过期、frame 错、`point_num` 不匹配、全 NaN 或算法失败。

### Q9：为什么要独立发布定时器？

下游需要稳定频率；同时输入停发后必须持续发 `valid=false`，不能让旧障碍继续有效。

### Q10：近场部分弧解决什么问题？

贴柱时 Livox 可能只返回一层或窄竖跨，垂直跨度和径向残差不满足正常门限。近场回退只允许传感器 0.8 m 内、横向展宽足够的簇。

### Q11：近场回退会不会放宽所有检测？

不会。远场继续用 0.30 m 垂直跨度和 0.05 m 径向残差；近场仍要求 ROI、圆拟合、半径和最大直径。

### Q12：如果原始 Livox 没有近柱回波怎么办？

算法不能推测不存在的数据。应检查雷达盲区、安装、姿态和轨迹；继续降低聚类阈值只会增加假阳性。

## 10. 5 分钟答辩讲解稿

### 0:00–0:35 项目定位

“点云模块位于感知和避障之间。它读取 Livox 原始回波和 MAVROS 位姿，输出 map 系柱体列表。点云只提供障碍，不直接控制飞机；避障节点根据列表计算 setpoint。”

### 0:35–1:25 数据流

“CustomMsg 先检查 frame 和点数字段，再逐点转为 PCL。每个点用 MAVROS pose 和雷达外参变换到 map，然后裁剪 ROI、体素降采样、统计去噪和欧氏聚类。每个簇再做圆拟合和形状筛选，最后用 10 Hz 定时器发布 ObstacleArray。”

### 1:25–2:30 算法重点

“体素负责降采样，去噪删除落单点，KdTree 聚类把相近点分组，圆拟合求中心和半径。正常柱需要垂直跨度和径向残差；贴柱时可能只有单层回波，因此 #94 增加受限近场回退。”

### 2:30–3:15 安全语义

“`valid=true` 空列表表示正常无柱，`valid=false` 才表示数据不可信。输入、pose、frame、point_num 或算法失败都失败关闭。定时器保证输出频率，并在断流后主动发无效。”

### 3:15–4:15 验证

“静态和移动 bag 均做了召回、中心误差、输出频率测试；移动 bag 可见柱召回约 67%，P95 中心误差约 0.2 m。自动测试 30 项通过，mock 能覆盖近场、断流、坏 frame 和坏点数字段。”

### 4:15–5:00 风险与结论

“最大风险是 Livox 近距离可见性。4efe8 最近点虽然几何距离很近，但原始回波在 0.5 m 内为 0，算法无法凭空补出障碍。我们通过阶段计数区分输入缺失和算法过滤，并通过点云、避障和任务状态机分层保证安全。”

## 11. 代码演示路径

### 演示 A：正常柱

```bash
roslaunch perception_pointcloud pointcloud.launch \
  mock:=true mock_scenario:=normal
rostopic echo -n 1 /pointcloud/obstacles
```

预期：`valid=true`，两根柱约在 `(2,0)` 和 `(4,1)`。

### 演示 B：近场部分弧

```bash
roslaunch perception_pointcloud pointcloud.launch \
  mock:=true mock_scenario:=near_arc
rostopic echo -n 1 /pointcloud/obstacles
```

预期：`valid=true`，一个柱中心约 `(0.6,0)`，半径约 `0.1 m`。

### 演示 C：错误 frame 失败关闭

```bash
roslaunch perception_pointcloud pointcloud.launch \
  mock:=true mock_scenario:=bad_frame
rostopic echo -n 1 /pointcloud/obstacles
```

预期：`valid=false`，`obstacles=[]`。

### 演示 D：测试

```bash
catkin_make run_tests_perception_pointcloud
catkin_test_results build/test_results/perception_pointcloud
```

预期：30 tests，0 failures。

### 演示时建议打开的源码顺序

1. `obstacle_extractor.h`：先讲参数和数据结构。
2. `pointcloud_node.cpp`：讲 ROS 输入、超时和 10 Hz 输出。
3. `obstacle_extractor.cpp`：讲算法主流程。
4. `mock_pointcloud_publisher.cpp`：讲怎么不依赖 Gazebo 复现问题。
5. `test/pointcloud_node_test.cpp`：讲失败关闭与恢复。

## 12. 记忆卡片

```text
6 个词记住整条链路：
输入 -> 变换 -> 裁剪 -> 降采样 -> 聚类 -> 拟合

3 个安全词：
超时关闭、坏消息关闭、位姿关闭

2 种空结果：
valid=true 空 = 正常没柱
valid=false 空 = 数据不可信

1 个近场限制：
只有 0.8 m 内、横向有宽度、圆拟合仍合法的簇才能走部分弧回退。
```

