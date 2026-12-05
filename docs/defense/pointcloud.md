# 点云答辩摘要

> 完整零基础代码手册：[perception_pointcloud 答辩与代码讲解手册](../../src/perception_pointcloud/docs/defense-code-guide.md)
>
> 历史验收附录：[defense-notes.md](../../src/perception_pointcloud/docs/defense-notes.md)

## 1. 30 秒开场

> 我负责把 Livox 激光雷达的一帧原始回波变成 `map` 坐标系下的柱体列表，并明确告诉避障节点这次结果是否可信。点云节点不控制飞机；它只输出 `/pointcloud/obstacles`。如果输入停流、frame 错误、点数量不一致或位姿不可用，它会持续发布 `valid=false`，不能把“不知道”伪装成“没有障碍”。

## 2. 输入和输出

| Topic | 类型 | 用途 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 每帧激光回波 |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 把传感器局部坐标转到 map |
| `/pointcloud/obstacles` | `mission_msgs/ObstacleArray` | 输出圆柱中心、半径、高度和 valid |

本模块不发布 setpoint，不决定任务状态，也不能用 Gazebo 真值代替 Livox。

## 3. 一段点云怎样变成障碍

```text
CustomMsg
 -> frame、point_num、点数、位姿时效检查
 -> NaN/Inf 和距离过滤
 -> sensor -> map 坐标变换
 -> 柱区 CropBox
 -> VoxelGrid 降采样
 -> StatisticalOutlierRemoval 去噪
 -> KdTree 欧氏聚类
 -> 每簇尺寸筛选
 -> 二维圆拟合
 -> 近中心分片合并
 -> ObstacleArray
```

### 为什么不能直接对 CustomMsg 调用 PCL ROS 转换

`CustomMsg` 不是普通 `PointCloud2`。代码必须逐点读取 `x/y/z/reflectivity`，再构造 `pcl::PointXYZI`。

### 为什么必须转到 map

点云原本在 `laser_livox`，避障目标和墙体在 `map`。变换是：

```text
T_map_sensor = T_map_base × T_base_sensor
```

`T_map_base` 来自 MAVROS 位姿，`T_base_sensor` 来自激光雷达安装参数。

### 为什么圆拟合之前要聚类

一个柱子的点要归成一簇，再估计共同圆心。若每个点各自当障碍，避障会收到大量重复斥力。

### 近场部分弧回退

近距离时可能只看到单层或很窄的一段柱面。常规柱面证据不足时，代码允许在受限条件下用部分弧估计圆柱，否则会把真实近柱全丢掉。

### 为什么独立定时发布

Livox 约 10 Hz，但发布器不能只在有点云时才发。独立 timer 会：

- 正常时重复发布最新有效结果；
- 输入停流后持续发布 `valid=false`；
- 防止最后一条旧障碍消息被 latch 或下游当成永真值。

## 4. `valid` 与空数组

| 输出 | 含义 | 避障/任务层动作 |
| --- | --- | --- |
| `valid=true, obstacles=[柱]` | 当前有可信柱体 | 按障碍规划 |
| `valid=true, obstacles=[]` | 管线正常，本次可信地没形成柱 | 没有历史近邻时可正常前进 |
| `valid=false` | 输入/位姿/格式/处理失败 | CROSS_OBSTACLES 安全悬停 |

以下情况会失败关闭：

- frame 错误；
- `point_num` 与数组长度不一致；
- 点数超限；
- 位姿不可用或时间不匹配；
- 点变换含 NaN/Inf；
- 算法异常。

答辩时不要说“空数组就是没有雷达数据”；先看 `valid`。

## 5. 代码入口

| 文件 | 看什么 |
| --- | --- |
| `include/.../obstacle_extractor.h` | 算法参数、Cylinder、ExtractionStats |
| `src/obstacle_extractor.cpp` | PCL 完整处理顺序、circle fit、部分弧回退 |
| `src/pointcloud_node.cpp` | pose/cloud callback、线程锁、独立发布 timer |
| `src/mock_pointcloud_publisher.cpp` | normal/empty/invalid/near_arc/bad_frame/malformed |
| `test/` | 算法 gtest、ROS 契约、mock near_arc |

一次调用：

```text
cloudCallback()
 -> mapFromSensor(scan_stamp)
 -> CustomMsg -> PCL
 -> ObstacleExtractor::extract()
 -> latest_output_
publishCallback()
 -> 检查输入是否超时
 -> /pointcloud/obstacles.publish()
```

完整函数和参数见包内手册。

## 6. 关键验证

### 包内

- 点云 `run_tests_perception_pointcloud` 历史结果为 30 tests、0 failure；
- 算法 gtest 12/12；
- `near_arc` mock 实启动输出一根近柱，中心约 `(0.596,0)`、半径 `0.103 m`、高度 `1.37 m`；
- `bad_frame`、`malformed` 持续 `valid=false`；
- 位姿停更后从有效柱结果转 `valid=false`。

2026-12-05 文档 PR #116 的全仓 CI 为 280 tests；这是文档 PR 的 CI 结果，不能改写成最终候选点云实时飞行测试。

### 原始移动 bag

旧版 4e5 raw bag：

- `pillar_6` 输出约 22.191–23.375 s、23.683–24.572 s；
- 中间约 0.308 s 缺口，可由避障短时记忆覆盖；
- 输出在 0.65 m 慢速包络内，随后进入近距硬区。

### 最关键边界

seed 42 某次最近接近时刻：

- 最近柱 `pillar_6` center 约 `(2.0777,-0.1049,1.2995)`；
- 水平中心距约 `0.2258 m`；
- 原始 Livox 在柱心 0.5 m 内回波为 0；
- 最近回波距轴约 `1.957 m`。

因此 #94 在该时刻无法输出。不是 PCL 把柱点过滤掉，而是传感器没有输入。

当原始回波存在时，#94 点云 + #91 避障联合链路已验证速度 `0.800 -> 0.150755 m/s`。

## 7. 残余风险

### #80 仍 open

当前可证明：

- 有回波时，部分弧和近距安全链路工作；
- 无回波时，点云不能补造障碍；
- 任务采用柱区 2.0 m 高航线和输入失效悬停作为系统兜底。

不能证明：

- 所有姿态、所有最近接近点都必出柱；
- 真实近柱硬制动在零回波下还能触发。

### 单槽回调风险

点云消息负载大，节点优先保留最新扫描。极端调度下可能丢一帧，但现有接口、mock 和已有 bag 未发现 `valid` 语义失败。答辩时应说明“最新帧优先”是吞吐/实时性取舍。

## 8. 十个答辩问答

### 1. 你们具体做了什么？

> 把 Livox CustomMsg 转 PCL，完成坐标变换、降采样、去噪、聚类、圆拟合和分片合并，输出 map 系 ObstacleArray。

### 2. 为什么不用 Gazebo 的柱坐标？

> 真值只能离线判卷。生产节点若订阅真值，就绕过了 Livox 和点云算法，不能证明任务能力。

### 3. 为什么先做配准？

> 避障需要障碍相对全局任务的位置。传感器局部点必须转成飞机 map 位姿下的世界位置。

### 4. 空点和无效点的区别？

> 有效空云代表这次没有可形成柱的回波，发布 `valid=true, []`；NaN/Inf、格式错误、位姿失败或停流代表无法信任，发布 `valid=false`。

### 5. 为什么独立发布？

> 保证下游稳定约 10 Hz，并在 Livox 停流时连续发 invalid，而不是让最后一条旧障碍看起来一直有效。

### 6. 怎么避免一个柱子报成很多障碍？

> 先欧氏聚类，一簇只拟合一个圆柱；近中心分片再合并，最后按位置去重和排序。

### 7. 近柱为什么需要部分弧回退？

> 近距离只看到一小段柱面，常规拟合证据不足。受限回退能在满足尺寸/距离条件时保留障碍，减少近距离漏检。

### 8. 为什么最近点还是可能漏？

> 最新诊断显示某些姿态原始 Livox 在柱心 0.5 m 内已是 0 回波，最近回波在约 1.96 m。算法没有输入，不能凭空恢复。

### 9. 当前最大的风险是什么？

> 近距传感器可见性，不是把所有正常回波都解析错。我们把它作为 #80 保留，并用高航线和任务/避障失效保持兜底。

### 10. 哪个证据最能证明近距安全？

> 当原始回波存在时，真实 bag 中速度从约 0.8 降到 0.1508 m/s；零回波时刻则明确判为输入缺失，不拿历史障碍继续假设。

## 9. 现场低风险演示

有 Noetic：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_perception_pointcloud
catkin_test_results build/test_results/perception_pointcloud
roslaunch perception_pointcloud pointcloud.launch mock_scenario:=near_arc
rostopic echo /pointcloud/obstacles
```

如果没有 ROS，展示：

1. 包内手册数据流图；
2. `valid=true []` 与 `valid=false` 的代码分支；
3. 近柱 0.5 m 无回波 bag 证据；
4. 有回波时 speed 0.8 -> 0.1508 的联合证据。

不要现场启动第二个 Gazebo。

## 10. 必须记住

1. 点云输出障碍，不控制飞机。
2. 空数组与 `valid=false` 不同。
3. 独立 timer 保证停流时持续 invalid。
4. 近场部分弧回退只在受限条件使用。
5. 有回波时联合近距制动有效；零回波是不可恢复的感知输入边界。
