# perception_pointcloud 答辩材料

> **文档定位：历史验收附录。** 完整、面向零基础队友的讲解以
> [`defense-code-guide.md`](defense-code-guide.md) 为准。
>
> 当前生产代码基线为 `ef1e4fb`，整机候选为 `b8afaae`。
> 下文 `cdda418` 的三 seed 指标仅作为历史验收数据保留，不代表最新整机候选。
>
> 更新日期：2026-12-05。本文是 Markdown 归档，不另生成 Word 或 PDF。
> 任务书 PDF 仅作为只读依据，接口以 `docs/interfaces.md` 为准。

## 1. 具体工作

点云模块负责把 Livox 原始扫描转换成避障节点可直接使用的柱体障碍列表：

- 订阅 `/livox/lidar` 和 `/mavros/local_position/pose`。
- 将 `livox_ros_driver2/CustomMsg` 转为 PCL 点云，使用登记的 Livox 外参和 MAVROS `map` 位姿完成坐标变换。
- 通过 CropBox、VoxelGrid、StatisticalOutlierRemoval、KdTree 欧氏聚类和圆柱拟合提取柱体。
- 以 10 Hz 发布 `mission_msgs/ObstacleArray`，frame 固定为 `map`。
- 输入中断、位姿失效、frame 错误、消息畸形、全无效点或处理失败时持续发布
  `valid=false, obstacles=[]`，避免下游沿用陈旧障碍。

## 2. 关键问题与方案

### 2.1 移动柱区漏检与近距过滤

早期参数使用 `min_range=0.25 m`。无人机接近柱体后，碰撞邻域的回波可能低于该范围而被提前删除。

- PR #87 将下限调整为 `0.05 m`，仍排除零距离和自回收点。
- 增加提取统计：
  `input → finite → range → ROI → voxel → denoised → clusters → near_partial`。
- 这样可以从日志判断漏检发生在输入、范围、ROI、降采样、去噪、聚类还是形状筛选阶段。

### 2.2 近场单层 Livox 回波

真实数据中，柱体贴近传感器时可能只剩一层水平弧或近顶边缘回波，垂直跨度远小于正常的
`0.30 m`；小弧的圆拟合残差也不稳定。

- PR #94 增加受限的 near-field partial-arc 回退。
- 只有簇质心距传感器不超过 `near_field_radius=0.80 m`，且横向包围跨度至少
  `near_min_xy_span=0.05 m` 时才允许绕过常规垂直跨度和径向残差门槛。
- 仍必须通过圆拟合、半径范围、ROI 和最大直径检查。
- 输出半径取圆拟合半径和包围半径中的较大值，偏保守。
- 远方稀疏点、直线噪声和远离传感器的部分弧仍按原规则拒绝。

### 2.3 真实可见性边界

2026-12-05 的 4efe8 架次中，pillar_6 最近真值时刻约为 `22.490 s`、中心距
`0.2258 m`，但对应原始扫描在柱心 `0.5 m` 内没有有效回波，最近回波距柱心约
`1.957 m`。因此该架次无法通过点云算法恢复该时刻的障碍。

答辩时应明确：

- 点云算法不能从不存在于传感器输入中的回波推断障碍。
- 本次结果属于 Livox 可见性/轨迹覆盖限制，不是继续降低聚类门限能够解决的问题。
- 仍需一次 pillar_6 在 `0.3–0.5 m` 内保持原始回波的整机复飞，才能闭环验证点云输出和避障制动。

## 3. 代码拆解

| 文件 | 职责 |
| --- | --- |
| `include/perception_pointcloud/obstacle_extractor.h` | 参数、圆柱结构、管线统计和提取器接口 |
| `src/obstacle_extractor.cpp` | 范围与 frame 后处理、刚体变换、PCL 管线、圆柱拟合、去重、近场部分弧回退 |
| `src/pointcloud_node.cpp` | ROS 订阅、位姿外参、消息校验、10 Hz 发布、超时和历史障碍失效 |
| `src/mock_pointcloud_publisher.cpp` | 正常、空、无效、近场弧、错误 frame、畸形消息、点云停发、位姿停发场景 |
| `test/obstacle_extractor_test.cpp` | 算法参数、坐标变换、近场弧、远场拒绝、空帧与无效帧 |
| `test/pointcloud_node_test.cpp` | ROS 传输层成功、失败关闭和恢复语义 |

数据处理顺序：

```text
CustomMsg
  -> finite XYZ
  -> range gate
  -> map transform
  -> pillar ROI crop
  -> voxel downsample
  -> statistical denoise
  -> Euclidean clusters
  -> cylinder/partial-arc validation
  -> deduplicate
  -> ObstacleArray @ 10 Hz
```

## 4. 可展示验证

- Algorithm gtest：12 个用例。
- ROS 节点 rostest：覆盖启动无数据、正常柱、空结果、全 NaN、错误 frame、
  `point_num` 不一致、点云断流、位姿断流及恢复。
- Mock rostest：同时启动 `pointcloud_node + mock_pointcloud_publisher`，验证 `near_arc`
  经真实 ROS 传输输出近柱。
- Noetic CI：构建与全工作区测试。
- `near_arc` mock：应输出一个中心约 `(0.6, 0.0)`、半径约 `0.1 m` 的近柱。
- `bad_frame`、`malformed`、`invalid`、`stopped`、`pose_stopped`：
  最终均应输出 `valid=false, obstacles=[]`。

具体实时与 rosbag 指标见上方 README 的“2026-12-01 虚拟机验收”、
“2026-12-04 seed 42 移动过柱区回归”和“实时 Gazebo 静态验收”。

历史集成候选 `cdda418` 已完成 seed 42、7、2026 三 seed **3/3**；三 seed 均越过柱区，
Gazebo 真值几何复核柱体净空均大于 0.59 m。详细证据见
`src/mission_control/docs/validation.md`。

## 5. 学习体会

1. **接口语义比“有数据”更重要。** `valid=false` 必须立即让下游停止，正常空列表和输入失效不能混用。
2. **过滤顺序会改变召回。** 同一个柱体在远处能召回，不代表贴柱时仍可见；近距范围门限需要用真实数据校准。
3. **形状先验必须有边界。** 近场回退只应覆盖明确的局部退化情况，不能为了单帧通过而全局降低阈值。
4. **必须区分原始输入缺失和算法失败。** 阶段点数统计能快速定位问题，避免把传感器盲区误诊为聚类参数问题。
5. **回放调度会影响覆盖率。** 单槽回调可能丢扫描，所以测试要同时看新扫描覆盖率、输出频率、最大间隔和恢复行为。
6. **安全功能需要分层。** 点云负责尽量提供正确障碍；避障负责近距硬制动；任务状态机负责超时和 `SAFE_HOLD`。任何一层都不能假设另一层永远正常。

## 6. 常见问答

**为什么不用 Gazebo 真值？**

真值只用于仓库外离线评分；生产节点只读取 Livox、MAVROS 位姿、外参和本包参数。

**为什么 `valid=true, obstacles=[]` 不能直接视为异常？**

它表示本次输入和处理正常，但当前没有柱体。只有输入缺失、位姿失效、消息畸形或处理失败才是
`valid=false`。

**为什么要去重？**

同一柱体在纵向可能因扫描弱点断成多个簇；按中心和高度合并可以减少重复障碍。但相邻柱中心距离不能误合并，因此重复距离和最大直径需同时约束。

**近场回退会不会把墙当柱？**

回退限定在柱体 ROI 和传感器 0.8 m 内，仍要求横向跨度、圆拟合半径、最大直径和 ROI 检查。
实际 bag 的相同时间戳 A/B 没有观察到新增批量假阳性；持续漏检仍需单独记录。

