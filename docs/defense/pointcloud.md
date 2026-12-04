# 点云答辩指南

负责人口径：@Ivonne327，负责 `perception_pointcloud`。该模块的核心目标是回答一个很窄的问题：当前 Livox 扫描中，有哪些柱子足以影响避障，以及这批结果是否可信。

## 1. 30 秒开场

> 点云模块订阅 `/livox/lidar` 的 `livox_ros_driver2/CustomMsg` 和 MAVROS map 位姿，先转到 map 系，再用 PCL 的 CropBox、VoxelGrid、统计去噪和欧氏聚类处理，最后对簇做圆柱几何筛选与最小二乘拟合，发布 10 Hz 的 `ObstacleArray`。接口只描述柱体；正常空帧发 `valid=true, obstacles=[]`，没有输入、输入超时、错误 frame、位姿失效或全无效点则发 `valid=false, obstacles=[]`，让避障立即悬停而不是使用陈旧结果。

## 2. 具体负责的工作

| 工作 | 证据 |
| --- | --- |
| Livox `CustomMsg` 接收、点转换和 ROS 节点 | `src/pointcloud_node.cpp`；C++ 可执行名 `pointcloud_node` |
| map 坐标变换、ROI、PCL 管线和圆柱拟合 | `src/obstacle_extractor.cpp`、`obstacle_extractor.h` |
| 10 Hz 独立发布和失败关闭语义 | `publishCallback()`、`invalidOutput()`、`input_timeout=0.40` |
| 地面、墙体、门环和视觉区排除 | ROI + 点高 + 纵向跨度 + 半径 + 圆周残差 |
| 同柱分片合并和近距回波恢复 | `duplicate_center_distance=0.30`；#87、#94 |
| 静态/移动 bag、实时 Gazebo 和 mock 测试 | README 的历史回放表、`obstacle_extractor_test`、`pointcloud_node_test` |

## 3. 输入、输出与集成边界

### 输入

| Topic | 类型 | 用途 |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 每点 `x/y/z/reflectivity/offset_time/tag/line` |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | `map_from_base` 位姿；默认与扫描时间差不超过 `0.50 s` |

参数 `sensor_frame=laser_livox` 用于拒绝错误 frame；`sensor_xyz=[-0.025,0,0.13]` 和 `sensor_rpy=[0,0,0]` 是 Livox 相对 `base_link` 的本包外参。转换链是 `map_from_sensor = map_from_base * base_from_sensor`。

### 输出

`/pointcloud/obstacles`，`mission_msgs/ObstacleArray`：

- `header.frame_id=map`；
- `valid=true` 时 `obstacles` 是本次扫描结果，可以正常为空；
- `valid=false` 时 `obstacles` 必须忽略；
- `Obstacle.center` 是柱体底面中心，`radius/height` 单位为米；
- 节点只报告柱子，不报告门、环、墙和地面。

### 不负责

- 不识别二维码、图片、门或环。
- 不发布控制指令。
- 不读取 Gazebo 动态真值。
- 不跨包读取墙体或任务常量；ROI 与安装参数由本包配置。

## 4. 方案原理

### 4.1 一次扫描的数据链

```text
CustomMsg
  -> 非有限点/距离筛选
  -> 按扫描 stamp 查询最近 MAVROS 位姿
  -> map_from_base * base_from_sensor
  -> 转 map 系并 CropBox
  -> VoxelGrid(0.03 m)
  -> StatisticalOutlierRemoval
  -> KdTree Euclidean Cluster
  -> 垂直跨度/包围直径/半径/圆周残差筛选
  -> 最小二乘圆拟合
  -> 底面中心、半径、高度
  -> 近中心分片合并
  -> ObstacleArray
```

### 4.2 关键过滤

- `min_range=0.05` 只排除零距离和自回收点；不能再回到 0.25，否则机体贴柱时碰撞邻域回波会被过滤。
- ROI 默认 `x∈[0.5,6.5]`、`y∈[-1.9,3.9]`，对应 map 系柱区；地面、门环区和视觉区不进入圆柱列表。
- `min_point_height=0.05`、`max_point_height=1.65` 去掉地面与柱顶以上点。
- Voxel 边长 `0.03 m` 比第三关示例更细，防止半径 `0.10 m` 柱子被过度降采样。
- 欧氏聚类 `0.22 m`；`min_cluster_points=8`。
- 圆柱半径范围 `[0.04,0.25] m`，高度范围 `[0.40,1.80] m`，最大簇直径 `0.70 m`，正常纵向跨度至少 `0.30 m`。

### 4.3 圆拟合

`fitCircle()` 对每个簇先减去二维质心，再解线性化圆方程：

```text
2*x_i*a + 2*y_i*b + c = x_i^2 + y_i^2
radius^2 = c + a^2 + b^2
```

使用 `colPivHouseholderQr()`；然后计算
`abs(distance(point, center)-radius)` 的中位残差，低于 `max_radial_error=0.05 m` 才接受。高度取簇内 z 的 98% 分位减 `ground_z`，避免单点噪声把高度拉满。

### 4.4 分片合并

Livox 近场或遮挡可能把同一柱切成上下两段。通过普通聚类会产生两个中心很近的圆柱。`duplicate_center_distance=0.30` 命中后：

- 中心与半径按点数加权；
- 高度取两段较大值；
- 点数相加；
- 输出按 x、y 排序稳定。

该修复来自早期同一柱重复实例。关掉统计去噪或只增大聚类距离会增加漏检，因此没有采用。

### 4.5 近距单层部分弧

贴柱时，Livox 可能只收到一层水平环，垂直跨度约几厘米，低于正常 `0.30 m`；圆柱径向残差也可能因短弧偏大。`near_field_radius=0.80 m` 内允许受限回退：

- 簇横向跨度至少 `near_min_xy_span=0.05 m`；
- 圆拟合半径仍在 `[0.04,0.25] m`；
- 半径取拟合值和包围半径的较大者；
- 远场仍使用正常纵向跨度和径向残差门槛。

回退只针对近场，不是全局放宽圆柱条件。

### 4.6 为什么独立定时发布

`cloudCallback()` 处理最新扫描并缓存 `latest_output_`；`publishCallback()` 以 10 Hz 独立发布。即使某帧处理慢，输出频率也不会被点云回调节奏直接拉断。但当前 callback queue 为 1，处理吞吐不足时可能覆盖中间扫描，这是实测中最大新扫描间隔曾达到 `0.51 s` 的原因之一。

### 4.7 `valid` 语义

| 情况 | 输出 |
| --- | --- |
| 启动后尚未收到 Livox | `valid=false, obstacles=[]` |
| 空 `CustomMsg`/空扫描 | `valid=true, obstacles=[]` |
| 全非有限点 | `valid=false, obstacles=[]` |
| 错误 frame、`point_num` 与数组长度不符 | `valid=false, obstacles=[]` |
| MAVROS 位姿缺失、frame 非 `map`、时间差过大、四元数零 | `valid=false, obstacles=[]` |
| 输入 `CustomMsg` 超过 `input_timeout=0.40 s` | 持续 `valid=false, obstacles=[]` |
| 正常扫描但没有满足圆柱几何的簇 | `valid=true, obstacles=[]` |

超时无效消息的 stamp 使用当前 ROS 时间，避免下游把重复的旧 stamp 误当新扫描。

## 5. 贴合真实函数的代码阅读路线

1. `src/perception_pointcloud/include/perception_pointcloud/obstacle_extractor.h:17` 的 `ExtractorParams`：先看所有阈值和测量含义。
2. `src/obstacle_extractor.cpp:26` 的 `fitCircle()`：线性圆拟合和中位残差。
3. `obstacle_extractor.cpp:85` 的 `validate()`：参数之间的合法性，例如直径不能小于允许直径。
4. `obstacle_extractor.cpp:121` 的 `extract()`：完整算法主入口。
5. `extract()` 前半段：点数上限、map transform、有限与距离过滤。
6. `extract()` 中段：CropBox、VoxelGrid、SOR、KdTree 聚类。
7. `obstacle_extractor.cpp:243–316`：簇包围、近场判定、圆拟合和高度筛选。
8. `obstacle_extractor.cpp:319–343`：同柱合并和排序。
9. `src/pointcloud_node.cpp:47` 的 `loadParameters()`：参数加载、frame、超时和默认外参。
10. `pointcloud_node.cpp:114` 的 `mapFromSensor()`：位姿时间差、四元数归一化和外参组合。
11. `pointcloud_node.cpp:157` 的 `cloudCallback()`：消息校验、转换、算法调用和失败关闭。
12. `pointcloud_node.cpp:262` 的 `publishCallback()`：10 Hz 发布和输入超时。
13. `test/obstacle_extractor_test.cpp`：从理想圆柱到部分弧、远场拒绝、分片合并。
14. `test/pointcloud_node_test.cpp`：真实 ROS 消息链路下的正常、空、无效、超时和恢复。

## 6. 关键失败案例与修复

| 现象 | 判断依据 | 修复 | 限制 |
| --- | --- | --- | --- |
| 同一柱出现两个实例 | 原提交在静态 bag 有 6 个重复，最近中心距离约 `0.0162 m` | 合并 `0.30 m` 内的近中心分片 | 距离过大会合并相邻柱，因此默认只用于同一柱 |
| 贴柱时柱子消失 | 回波距离小于旧 `min_range=0.25 m` | 下限降到 `0.05 m`，保留碰撞邻域点 | 不创造本来没有的回波 |
| 柱顶近场只有一层水平环 | 垂直跨度约 0.005–0.148 m，低于 0.30 m | 0.8 m 内、横向足够宽时允许受限部分弧 | 远场不适用，避免稀疏墙段假阳性 |
| 移动回放偶尔 `valid=false` | 单槽回调被覆盖，最大新扫描缺口到 0.51 s | 通过独立 10 Hz 发布保持流，超时明确失效 | 不是修复原始吞吐；需提升处理能力或录包节流 |
| headless 默认 Livox 不出帧 | 原生扫描传感器需要 `<always_on>true</always_on>` | 地图模型覆盖修复；上游已有提交 | 模型搜索路径和插件加载仍需实际验证 |
| 最近柱位置没有障碍输出 | 原始包在某些时段柱心 0.5 m 内没有有效回波，管线统计 `near_partial=0` | 无法由点云算法恢复；转为传感器视场/轨迹验收 | 不能在硬件未返回点的帧里“检出”障碍 |
| `sensor_frame` 为空时误接受 | 旧逻辑可能放过错误 frame | 配置 `laser_livox`，空值可显式关闭检查；测试错误 frame | 实际 frame 必须和传感器插件一致 |

## 7. 测试与历史证据

### 单元/ROS 测试

`README.md` 的历史 VM 记录为完整 `catkin_make` 通过，点云测试 `21 tests, 0 errors, 0 failures, 0 skipped`。覆盖：

- 标准圆柱、部分单侧弧、碰撞近距圆柱、近场单环部分弧；
- 远场部分弧拒绝、完整刚体变换、纵向分片合并、相邻柱保留；
- 去噪开关、地面/墙排除、空帧、全无效帧、参数校验；
- ROS 节点启动无数据、正常、空、无效、断流和恢复。

#94 合入后团队 CI 记录为全工作区 `228 tests, 0 errors, 0 failures`，点云包 `27 tests`；当前 README 仍保留更早的 21 项历史记录，因此答辩时应说明两者对应不同提交。

### seed 42 静态 bag

- 151 帧 Livox，仿真 15 s；
- 输出 151 条，实际 `10.066 Hz`；
- 148 条有效、3 条失效；
- 可见柱实例召回 `82.6%`（441/534），6 个可见实例中唯一命中 5 个；
- 重复实例 0；
- 中心误差均值/P95 `0.1430/0.1913 m`；
- 半径误差均值 `-0.0187 m`，高度误差均值 `-0.3564 m`。

该样本在出生点静止，不能代表飞行穿柱。

### seed 42 移动回放

| 指标 | r2 | r3 |
| --- | ---: | ---: |
| 可见柱实例召回 | 67.8% | 66.7% |
| 仅有效输出帧召回 | 71.15% | 71.35% |
| 中心误差 P95 | 0.1997 m | 0.2000 m |
| 同柱重复 / 近距重复对 | 0/0 | 0/0 |
| 最大新扫描间隔（仿真） | 0.206 s | 0.510 s |

录包内原输出同口径召回为 53.0%，所以这两轮没有发现相对旧输出的回归；但 `16.360 s` 局部样本仍只匹配可见柱 3/8，说明遮挡和近场覆盖不足。

### 实时 Gazebo 静态

- 119 帧 Livox，`9.997 Hz`；
- 118 条障碍输出，`9.999 Hz`；
- 可见柱实例召回 60.5%（366/605），6/7 唯一柱被检出；
- 中心误差均值/P95 `0.1299/0.1704 m`；
- 场景只在出生点静止，不是飞行闭环。

### #94 近场修复的最新增量证据

完整 raw Livox 回放的近柱输出窗口为 `22.191–23.375 s` 和 `23.683–24.572 s`；同一个 pillar_6 最近点 `23.484 s` 落在两段之间，缺口 `0.308 s`，小于避障 `0.35 s` 的记忆窗口。按输出和真实位姿计算，`22.191 s` 首次进入 0.65 m 慢速包络，`22.865 s` 进入 0.10 m 硬区。与关闭近场回退相比，真柱输出实例增加 41 个，误差大于 0.35 m 的实例没有增加。

这仍是离线回放和理论映射，不能写成“整机 setpoint 已降到 0.15 m/s”。后续一次最近柱架次中，原始 Livox 在柱心 0.5 m 内没有回波，证明“算法输出缺失”和“传感器没有观测”必须分开诊断。

## 8. 现场演示方案

### 正常、空、无效、停流

```bash
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=normal
rostopic echo /pointcloud/obstacles
```

依次切换：

```bash
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=empty
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=invalid
roslaunch perception_pointcloud pointcloud.launch mock:=true mock_scenario:=stopped
```

讲解重点：

- `normal`：两根柱、地面、区外墙和 NaN 点；输出两柱。
- `empty`：`valid=true` 且数组为空，表示扫描成功但无柱。
- `invalid`：全 NaN，必须 `valid=false`。
- `stopped`：10 帧后停点云但继续发位姿；0.4 s 后 `valid=false`，恢复输入后重新有效。

附加 mock 分支（近场单环、错误 frame、错误 `point_num`、只停位姿）可在对应分支/PR 中使用；若当前 checkout 没有这些场景，不应现场声称已加载。

### bag 回放

```bash
rosparam set use_sim_time true
roslaunch perception_pointcloud pointcloud.launch
rosbag record -O /tmp/pointcloud-output.bag /pointcloud/obstacles
rosbag play --clock seed42-livox.bag
```

展示 `header.frame_id=map`、约 10 Hz、正常空帧和输入断流。要同时展示管线日志：

```text
input -> finite -> range -> ROI -> voxel -> denoised -> clusters
```

这些阶段点数能回答“算法漏检还是原始扫描本就无可处理点”。

## 9. 评委会追问与参考回答

| 问题 | 参考回答 | 易错点 |
| --- | --- | --- |
| 为什么不用现成地面分割或深度学习？ | 任务只关心柱区中的规则圆柱，传统 PCL 管线可解释、CPU 可承受，输出直接满足半径和中心契约。代价是近场和遮挡需要专门测试。 | 不应说传统方法一定更准。 |
| 为什么 ROI 是 `x∈[0.5,6.5]` 和 `y∈[-1.9,3.9]`？ | 它是 map 系柱区的工程边界，来自任务坐标和 `x_world+9.5/y_world+4` 的实测偏移；转换本身仍使用 MAVROS 位姿，不用固定偏移代替旋转。 | 把 map/world 两套坐标混用。 |
| 柱心为什么能由点云得到？ | 对水平截面点做线性最小二乘圆拟合，再用中位径向残差筛选；不是简单取 cluster 质心。 | 质心在单侧弧或部分遮挡时会偏离圆心。 |
| 为什么高度误差均值是 -0.356 m？ | 只看可见回波并取 98% 分位，柱顶或下半遮挡会低估；高度足够用于避障 z 重叠，不能当测量级柱高。 | 隐去误差，只报中心误差。 |
| 为什么召回只有约 60–83%？ | 可见定义、遮挡、近场扫描形态、单槽回调和 map 标定都有影响；离线统计包含部分可见柱。 | 把“可见实例”理解成“整根柱全可见”。 |
| 正常空数组与失败空数组有什么区别？ | `valid=true` 表示处理成功、无柱；`valid=false` 表示输入/位姿/处理失败，避障必须悬停。 | 把两者合并成一个空列表。 |
| 为什么输出有无效消息但 setpoint 不应停流？ | 点云会停顿；避障收到 `valid=false` 后应发悬停 setpoint 保持控制流，而不是让控制节点退出。 | 让点云发布频率直接决定 setpoint 频率。 |
| 为什么同柱合并距离是 0.30 m？ | 任务柱净距大于 1 m，而重复中心距离约 0.016 m；0.30 m 留有分片误差裕度且不会合并相邻柱。 | 说成“越近越合并”没有边界。 |
| 近场部分弧会不会增加假阳性？ | 远场不放宽，且要求近场、横向跨度、半径和包围尺度；#94 A/B 中 >0.35 m 的实例没有增加。 | 说成“任何小弧都当柱”。 |
| 为什么还有近柱碰撞风险？ | 当前失败证据显示某些时刻原始 Livox 在近柱区没有回波，传感器没有输入时算法无法输出障碍。解决方案是检查安装视场、轨迹和扫描覆盖，不是继续调聚类门限。 | 为通过测试强行放宽门限制造假阳性。 |
| 该接口为什么不去报告墙和门？ | 接口只把柱子交给避障；墙和边界由避障包参数化，门环由视觉与任务层处理，避免职责重复。 | 让点云承担所有地图结构。 |

## 10. 8–10 分钟讲解结构

| 时间 | 内容 |
| --- | --- |
| 0:00–0:40 | 问题定义：只输出柱子；输入、输出和 `valid` 三种语义 |
| 0:40–2:10 | 坐标变换与 PCL 管线，重点解释为何用位姿而不是固定平移 |
| 2:10–3:40 | 圆拟合、几何筛选、同柱分片合并 |
| 3:40–5:00 | 近距过滤和近场单层部分弧，解释正常阈值与受限回退 |
| 5:00–6:20 | 失败案例：同柱重复、贴柱丢失、单槽回调覆盖 |
| 6:20–7:40 | 静态/移动 bag 指标、实时静态指标和 `valid=false` 恢复 |
| 7:40–8:50 | mock/回放展示和逐阶段日志 |
| 8:50–9:40 | 未完成近柱真实闭环，交接到避障安全层 |

## 11. 学习体会（基于代码事实，不虚构亲历）

可以这样讲：

> 点云部分最大的学习点不是背出 PCL 管线，而是知道每一步会丢掉什么信息。距离下限会丢掉贴柱回波，体素会模糊小半径，统计去噪会丢掉稀疏部分弧，固定 ROI 会把任务边界写进配置，回调队列会丢掉来不及处理的扫描。另一点是“空结果”必须区分成功空帧和链路失效，否则下游会把漏检当成“前方无柱”。遇到近距离安全问题时，先看原始回波和逐阶段点数，再决定是改算法还是验证传感器视野；仅凭最终碰撞结果反复调阈值，容易牺牲远场精度且无法解释根因。
