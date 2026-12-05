# 节点接口契约 v1

> 本文件是四个方向实现与 mock 测试的共同依据。
> 输入 topic 和坐标关系于 2026-11-30 在标准 VM 实测。修改本文件或 `mission_msgs` 必须先开接口评审 issue，并在同一个 PR 中同步修改两者。

## 1. 坐标、时间与单位

- 自定义任务接口统一使用 MAVROS `map`，单位为米、弧度、秒。`map` 为 ENU，原点位于起飞点 H，轴向与 Gazebo `world` 基本一致。
- 名义转换关系为 `x_map ≈ x_world + 9.5`、`y_map ≈ y_world + 4`。任务书坐标转换为 `x_map ≈ x_task - 0.5`、`y_map ≈ y_task + 4`。
- z 使用相对起飞点高度，起飞与识别阶段的目标高度默认为 1.2 m。
- Gazebo `world`、`/gazebo/model_states` 和 `/mission/qr_text` 只用于测试真值，不参与最终任务控制。
- 原始传感器使用各自 header frame。转换到 `map` 必须使用 tf2，或使用本包参数中登记的标定外参与 MAVROS 位姿，禁止跨包读取源码常量。
- 任务运行中不得重新定义 `map` 原点。发生定位重置或坐标跳变时进入 `ABORT`。
- 感知消息的 header.stamp 取对应输入图像或点云的时间，任务与控制消息取当前 ROS 时间。禁止混用本机 wall time。
- 所有自定义数组消息的 `header.frame_id` 必须为 `map`。不使用姿态时必须填写合法单位四元数 `w = 1`，不得发送全零四元数。

固定目标的名义 `map` 坐标如下。

| 目标 | x | y | z |
| --- | ---: | ---: | ---: |
| H / 起飞点 | 0 | 0 | 0 |
| 二维码 | 13 | 0 | 0 |
| 图片候选点 1 | 15 | 2 | 0 |
| 图片候选点 2 | 15 | 0 | 0 |
| 图片候选点 3 | 15 | -2 | 0 |

随机布局的首门门面坐标由地图包通过 ROS parameter namespace 发布（2026-12-05，#11 方案 A；
**这是 ROS parameter namespace，不是任务 topic**）：

| 参数 | 类型 | 坐标系 | 设置方 | 含义 |
| --- | --- | --- | --- | --- |
| `/mission_layout/seed` | int | - | `mission_spawner` | 实际使用的随机 seed（显式传入或 `seed=-1` 自动生成），仅作溯源，不进控制链 |
| `/mission_layout/gate1` | dict `{"frame_id":"map","x":…,"y":…,"run_id":…}` | `map` | `mission_spawner` | 首门门面 map x（world x + 9.5）、通道中心 map y（world y + 4.0，即 1.5 / 2.5 / 3.5 三条门道之一）与本轮 roslaunch `run_id`；转换由地图包完成 |

生命周期与失效语义（#11 视觉侧复核 2026-12-05 条件 1/2/4）：

- `mission_spawner` 生成场景后**一次性原子写入** `/mission_layout/gate1`（单参数 dict，
  避免"新 x + 旧 y"读取窗口），并在启动时先删除上一轮参数；`mission_control` 要求
  dict 的 `run_id` 与当前 `/run_id` 一致，避免复用 ROS master 时读到陈旧布局。采纳后
  不再重读，飞行中无热更新。
- 读到旧 run ID 或当前 `/run_id` 尚不可用时，视为"本轮布局尚未到达"并继续轮询，
  不得永久锁死 fallback；只有当前 run ID 已匹配但内容非法时，才在本轮锁定完整固定
  观测点并记录 warn。
- `mission_control` 仅用该参数计算首门观测点 `(gate1_x - gate1_observe_offset_x,
  gate1_y, gate1_observe_z)`；禁止用它生成/修正 `PassageTarget.pose`、产生
  `visible=true`、替代图像门中心或绕过 kind/index 与错侧检查。
- 参数缺失：回落固定观测点 `gate1_observe_x/y/z`，行为与 2026-12-05 之前的版本一致。
- 当前轮参数存在但非法（非 dict、frame 非 `map`、NaN/inf、越界、非合法门道）：
  整体拒绝并记录 warn 日志，回落完整固定观测点，**不与默认值混用**。
- 观测点从固定值切到布局值、或在六个搜索航点间切换时，必须清空可见周期计数
  （`passage_visible_key/count/stamp`），旧点可见帧不得拼接进新点确认。
- 这些参数是地图包登记的几何目标，不是 Gazebo 真值读取通道，也不得写入答辩用的
  "感知识别成功"证据（答辩材料应区分"场景布局已知"与"门中心由当前图像识别确认"）。

## 2. 任务 Topic

| Topic | 消息类型 | 发布方 | 订阅方 | 发布规则 |
| --- | --- | --- | --- | --- |
| /pointcloud/obstacles | mission_msgs/ObstacleArray | perception_pointcloud | planning_avoidance | 10 Hz，持续发布 |
| /vision/recognitions | mission_msgs/RecognitionResultArray | perception_vision | mission_control | 5 Hz，持续发布 |
| /vision/passage_targets | mission_msgs/PassageTargetArray | perception_vision | mission_control | 5 Hz，持续发布 |
| /mission/goal | geometry_msgs/PoseStamped | mission_control | planning_avoidance | 进入新状态或目标变化时发布，`latch=true` |
| /mission/state | std_msgs/String | mission_control | 全体 | 状态变化立即发布，并以 1 Hz 重复，`latch=true` |
| /mavros/setpoint_raw/local | mavros_msgs/PositionTarget | planning_avoidance | mavros | 至少 20 Hz，持续发布 |
| /mavros/setpoint_raw/target_local | mavros_msgs/PositionTarget | mavros | mission_control | 仅用于确认 OFFBOARD 前已有稳定 setpoint 流 |

`planning_avoidance` 是 `/mavros/setpoint_raw/local` 的唯一发布者。其他节点只通过目标、状态和感知接口影响飞行，不得直接发布控制指令。

## 3. 消息语义

### 3.1 ObstacleArray

- `valid=true` 且 `obstacles=[]` 表示本次输入和处理正常，未检测到柱子。
- `valid=false` 表示输入失效或处理失败，`obstacles` 内容必须忽略。避障节点在 `CROSS_OBSTACLES` 阶段立即进入安全悬停。
- `Obstacle.center` 为柱体底面中心的 map 坐标，`radius` 和 `height` 单位为米。
- 本接口只描述柱子。地面、墙体、门和方环不得混入圆柱列表。

### 3.2 RecognitionResultArray

- `results` 包含当前图像周期内全部有效识别结果，空数组表示没有有效结果。
- 每种 `label` 每帧至多一项，重复检测保留置信度最高者。
- `label` 只使用 `qr:doubao`、`qr:qianwen`、`qr:pangu`、`pad:doubao`、`pad:qianwen`、`pad:pangu`。
- `RecognitionResult.header` 必须与外层数组的 frame 和 stamp 一致。
- `pose.position` 为二维码或图片中心的 map 估计位置。地面目标只使用 position，orientation 填 `w = 1`。
- 节点处理失败时发布空数组并记录错误。下游依据任务阶段决定等待、搜索或安全悬停，不能使用上一轮成功结果冒充当前检测。

### 3.3 PassageTargetArray

- `targets` 包含当前跟踪的门和方环，空数组表示没有跟踪目标。
- `kind` 使用 `PassageTarget.KIND_GATE` 或 `PassageTarget.KIND_RING`。
- 门按 map x 从小到大编号为 `index=1`、`index=2`，方环固定为 `index=1`。同一数组中 `kind + index` 必须唯一。
- `pose.position` 为通道中心的 map 估计位置。`pose.orientation` 的局部 `+x` 轴指向期望通过方向，主线为 map `+x`。
- `visible=true` 表示当前周期有可靠观测。`visible=false` 时 pose 只能作为历史估计，不得用于精确对齐或穿越。尚未锁存时，只要视觉数组仍有效且未超时，状态机可以继续沿登记的任务书合法几何航点搜索；取得连续可见并完整 XYZ 到达安全观测点后才可锁存中心。已锁存时，状态机可先到门前固定对齐点，再执行一次有界 `CROSS`；视觉数组本身仍须有效且未超时，横向/高度离开容差立即停止并重新对齐。
- 置信度范围为 0 到 1。目标切换时必须保持 kind 和 index 稳定，不得在相邻帧交换两道门的 ID。

## 4. 状态机契约

`/mission/state` 使用以下大写字符串。未列出的状态名不得发送。

| 状态 | 语义与主要迁移条件 |
| --- | --- |
| INIT | 等待 FCU、map 位姿和稳定 setpoint 反馈，完成后进入 TAKEOFF |
| TAKEOFF | 解锁并上升到 z=1.2 m，到达后进入 HOVER_3S |
| HOVER_3S | 在 1.2 m 稳定悬停 3 秒，然后进入 CROSS_OBSTACLES |
| CROSS_OBSTACLES | 穿越柱区，越过 map `x=6.5` 后进入所选门或环流程 |
| GATE_ALIGN | 按动态安全观测点与两个高度、三条合法门道搜索当前门；完整 XYZ 到达且取得连续新鲜可见后锁存中心，两道门依次执行 |
| GATE_CROSS | 对齐后锁存门外中心，低速沿门局部 `+x` 完成有界穿越；近平面短暂失锁不更新位姿，完成后进入下一道门或 QR_INSPECT |
| RING_ALIGN | 对准方环中心，有效对准后进入 RING_CROSS |
| RING_CROSS | 对齐后锁存环心，低速完成有界穿越；近平面短暂失锁不更新位姿，完成后进入 QR_INSPECT |
| RETURN_CORRIDOR | 预留状态名；门+环双项返回流程未实现，配置禁止启用 |
| QR_INSPECT | 在二维码上方等待同一 `qr:*` 标签连续 3 个有效周期，随后确定目标图片 |
| PAD_SEARCH | 按三个图片候选点搜索 `pad:<二维码类别>`，找到后进入 PAD_APPROACH |
| PAD_APPROACH | 对准匹配图片，最终降落前复核目标和识别时效 |
| LAND | 在匹配图片上方调用降落流程，接地后进入 DONE |
| DONE | 任务完成终态，保持最后安全目标，不再推进 |
| SAFE_HOLD | 可恢复异常时悬停，所需输入恢复后再回到被中断阶段 |
| ABORT | 不可恢复异常，记录原因并执行仍可用的最安全终止流程 |

门和环只选其一作为当前主线。`RETURN_CORRIDOR` 仅保留接口状态名，配置
`return_corridor_enabled=true` 会被拒绝；不得把枚举存在写成双项加分已实现。

## 5. 时效与失败处理

下列阈值是 v1 默认值，调参必须在 PR 中说明依据。消息时间使用 ROS 时间。

| 输入 | 超时 | 使用阶段与行为 |
| --- | ---: | --- |
| /mavros/local_position/pose | 0.5 s | 所有飞行阶段，失效后 SAFE_HOLD，持续失效则 ABORT |
| /pointcloud/obstacles | 0.5 s | CROSS_OBSTACLES 中 SAFE_HOLD，valid=false 时立即触发 |
| /vision/passage_targets | 0.6 s | 流超时或无效时 SAFE_HOLD；`visible=false` 禁止精确对齐/穿越，但可继续固定安全几何搜索，稳定锁存后的行为见 3.3 |
| /vision/recognitions | 0.6 s | QR/PAD 阶段停止依赖识别结果，按状态等待或 SAFE_HOLD |
| /mission/state | 2.0 s | planning_avoidance 失去任务状态后保持当前位置 |

`/mission/goal` 是锁存目标，不因发布时间较旧而自动失效。只有新目标、状态切换或安全异常才能取消当前目标。

识别数组为空属于正常感知结果，不等同于节点失联。QR_INSPECT 可以等待，PAD_SEARCH 可以继续搜索。进入 LAND 前必须存在时间未超期且类别匹配的图片识别结果。

FCU 断连、map 定位重置、连续控制失败或无法恢复的感知异常进入 ABORT。任何自动恢复都不得使用过期的门环或图片位姿继续前进。

`SAFE_HOLD` 的恢复条件按中断状态重新检查，并要求所有 blocker 连续清除
`safe_hold_recovery_dwell` 后才可继续；bringup 默认 2.0 s。持续不可恢复超过
`safe_hold_abort_timeout`（bringup 默认 15.0 s）进入 ABORT。越出 `CROSS`
横向/高度窗口后必须丢弃旧穿越中心；若 passage 流仍新鲜有效，恢复可回到
`ALIGN` 重新搜索，数组可以为空。该空数组特例不适用于普通 SAFE_HOLD。

## 6. 模块责任边界

| 模块 | 负责 | 不负责 |
| --- | --- | --- |
| perception_pointcloud | CustomMsg 输入、柱体提取、map 转换、ObstacleArray 有效性 | 门环识别、墙体建模、直接控制 |
| perception_vision | 二维码与图片识别、门环中心与 ID、识别结果时效 | 任务状态迁移、setpoint 输出 |
| planning_avoidance | APF、场地边界与静态墙体参数、速度限制、安全悬停、唯一 setpoint 流 | 修改感知目标、直接决定任务阶段 |
| mission_control | 状态机、目标点、PX4 模式、解锁与降落决策、结果日志 | 直接发布 setpoint、使用测试真值代替识别 |

静态墙体和场地边界由 `planning_avoidance` 使用本包参数配置。门环精确通过由 `mission_control` 选择目标并切换低速状态，由 `planning_avoidance` 执行控制。

## 7. MAVROS 服务

| Service | 类型 | 调用方 | 用途 |
| --- | --- | --- | --- |
| /mavros/set_mode | mavros_msgs/SetMode | mission_control | 请求 OFFBOARD |
| /mavros/cmd/arming | mavros_msgs/CommandBool | mission_control | 地面预检完成后解锁，接地后按需上锁 |
| /mavros/cmd/land | mavros_msgs/CommandTOL | mission_control | 对准正确图片后降落 |

INIT 必须确认 `/mavros/setpoint_raw/target_local` 已连续更新至少 1 秒，才能请求 OFFBOARD。禁止在 setpoint 流建立前解锁，禁止在空中直接强制上锁。

## 8. VM 输入 Topic

| Topic | 消息类型 | 配置频率 | frame 与状态 |
| --- | --- | --- | --- |
| /usb_cam/image_raw | sensor_msgs/Image | 30 Hz | `down::camera_link`，640×480，已收到 CameraInfo |
| /usb_cam/camera_info | sensor_msgs/CameraInfo | 30 Hz | `down::camera_link`，与图像配套 |
| /livox/lidar | livox_ros_driver2/CustomMsg | 10 Hz | `laser_livox`；仓库模型 `always_on` 修复后持续出帧已用于最终整机验证 |
| /livox/imu | sensor_msgs/Imu | 200 Hz | `imu_base_link` |
| /mavros/local_position/pose | geometry_msgs/PoseStamped | MAVROS 默认 | `map`，已收到消息 |
| /mavros/state | mavros_msgs/State | MAVROS 默认 | FCU 连接、模式与解锁状态 |

相机实测内参为 `fx = fy = 385.360084`、`cx = 320.5`、`cy = 240.5`，畸变参数为 `[0.01401476, 0.01596416, -0.00489736, 0.00298071, 0.25648364]`。相机相对 `base_link` 的模型安装位姿为 `(0, 0, -0.1, 0, 1.5708, 0)`，朝正下方。

`/livox/lidar` 每个点包含 `offset_time、x、y、z、reflectivity、tag、line`，不是 `sensor_msgs/PointCloud2`。插件源码把点云 frame 设为 `laser_livox`；点云节点必须按登记外参和 MAVROS 位姿转到 `map`。Livox 模型相对 `base_link` 位于 `(-0.025, 0, 0.13)`。

图像与点云 topic 一律做成 launch arg 或 ROS 参数。常量出帧问题已经通过模型
`<always_on>true</always_on>` 和 bringup 模型路径修复；但这不表示任意空间姿态下
柱面都一定有回波。低空最近柱仍可能出现原始 Livox 零回波，点云不得伪造障碍，
任务/避障必须按输入失效安全保持。

## 9. Mock 与迁移要求

- mock publisher 必须使用本文件的完整消息类型、频率、frame 和失败语义，不能只构造理想成功数据。
- 各方向至少测试正常数据、空结果、输入停止和无效数据四类情况。
- 旧 `/vision/recognition` 由 `/vision/recognitions` 替代，旧 `/vision/gate_pose` 由 `/vision/passage_targets` 替代，不保留静默兼容。
- 各包在后续 PR 中更新自己的节点、mock 和包内 AGENTS.md。共享接口与本文件只允许在接口 PR 中修改。
- 公共 rosbag 存放在仓库外约定位置。测试真值只能用于断言和误差统计。
- 集成测试由 mission_control 执行 `roslaunch mission_control bringup.launch seed:=<N> gui:=false`，至少覆盖 3 个不同 seed。
- 上游 seed 已接入 `spawn_random.py`，同一 seed 的布局可复现，日志中的 `LAYOUT seed=...` 可用于布局对照。

## 10. 接口变更流程

1. 开接口评审 issue，写明动机、新契约和受影响的包，@ 相关负责人。
2. 在同一个 PR 中修改 `mission_msgs` 与本文件。
3. CI 通过后按快速协作流程 squash 合并，合入后在 issue 里通知受影响方。
4. 各负责人同步更新自己包的实现、mock 与 AGENTS.md。
