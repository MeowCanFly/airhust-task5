# planning_avoidance — 人工势场避障（接口契约 v1）

方向：避障。负责人 @March621。对应 `docs/task-breakdown.md` 任务 **A1**。
本包是 `/mavros/setpoint_raw/local` 的**唯一发布者**（契约 §2）。

最终验收、风险边界和答辩素材见
[`docs/FINAL_REPORT.md`](docs/FINAL_REPORT.md)（Markdown 归档）。

面向零基础队友的完整链路、源码、公式、参数、问答、五分钟讲稿和演示路径见
[`docs/DEFENSE_AND_CODE_GUIDE.md`](docs/DEFENSE_AND_CODE_GUIDE.md)。

## 责任边界（契约 §6 / §7）

负责：APF、场地边界与静态墙体（本包参数）、速度限制、安全悬停、唯一 setpoint 流。
不负责：修改感知目标、决定任务阶段、**调用任何 mavros 服务**——
`set_mode` / `arming` / `land` 全部由 `mission_control` 调用。
本节点只保证 OFFBOARD 请求前 setpoint 流已持续稳定（≥20 Hz，默认 30 Hz），
`mission_control` 通过 `/mavros/setpoint_raw/target_local` 确认后才会请求 OFFBOARD。

## 接口（全部来自 docs/interfaces.md，topic 一律私参可改）

| 方向 | Topic | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | /pointcloud/obstacles | mission_msgs/ObstacleArray | 10 Hz；`valid` 语义见下 |
| 订阅 | /mission/goal | geometry_msgs/PoseStamped | latch；**不因时间旧而失效**，只有新目标替换 |
| 订阅 | /mission/state | std_msgs/String | latch + 1 Hz；契约 §4 的 16 个状态 |
| 订阅 | /mavros/local_position/pose | geometry_msgs/PoseStamped | map 系位姿 |
| 订阅 | /mavros/state | mavros_msgs/State | FCU 连接状态 |
| 发布 | /mavros/setpoint_raw/local | mavros_msgs/PositionTarget | ≥20 Hz 持续 |

坐标一律 MAVROS `map`（ENU，原点起飞点 H，米/弧度/秒）。
输出统一 ENU 直发，ENU→NED 由 MAVROS 完成（`local_cb` 对非 BODY 帧一律转换，
mavros 1.20.1 setpoint_raw.cpp）；节点**不做预转换**，否则双重转换（PR #36 评审）。
`type_mask` 只忽略加速度与 yaw_rate（`IGNORE_AFX|AFY|AFZ|YAW_RATE`），绝不发全忽略。

## 安全行为（契约 §3.1 / §5）

| 情况 | 行为 |
| --- | --- |
| 从未收到位姿 | 不发任何指令（禁止未初始化输出） |
| 位姿超时 0.5 s | 保持最后位置，流不断 |
| 任务状态缺失 / 超时 2.0 s | 保持当前位置（INIT 前也持续发流，供 OFFBOARD 预检） |
| 未知状态名 | 保持位置并告警 |
| SAFE_HOLD / ABORT / DONE / LAND | 原地保持（降落/终止由 mission_control 负责） |
| FCU 断连 | 保持位置等待恢复 |
| 无目标 | 安全悬停 |
| CROSS_OBSTACLES 中障碍缺失 / 超时 0.5 s / `valid=false` | **立即**安全悬停 |
| `valid=true` 且空列表（无近邻历史） | 正常结果（没有柱子），照常飞 |
| `valid=true` 且空列表（`~near_obstacle_memory` 内曾有近邻） | 沿用最近近邻做短时制动/绕行，不立即恢复全速 |
| 近邻记忆过期后的 `valid=true` 空列表 | 恢复契约的正常空结果语义，照常飞 |
| 其他阶段障碍失效 | 忽略柱子内容（墙体/边界仍生效），不悬停 |
| GATE_CROSS / RING_CROSS（可配） | 低速 `~low_v_max`（默认 0.3 m/s） |
| GATE_ALIGN/RING_ALIGN（`~precise_yaw_states`） | **偏航冻结**为进入该状态时的航向，不追方位角（#13：避免转机头致门/环失锁） |
| GATE_CROSS/RING_CROSS（`~cross_yaw_states`） | 视觉对齐提交后机头固定 `~cross_yaw=0`，与门环 map `+x` 轴一致，减小斜机身擦墙 |
| GATE_ALIGN / RING_ALIGN 到达观测点 | XY/z 锚定不动，围绕冻结航向做有界三角偏航扫描，提供物理视野（#13/#47） |
| 扫描中 goal 改变 / 离开 reached / 状态切换 / 安全保持 | 立即停止扫描；Goal 更新且仍处于 reached 时，须先离开 reached 才允许新扫描 |
| 导航近目标（水平距离 < `~yaw_freeze_dist`） | 偏航保持当前航向（方位角对小位移敏感，会摆出大角度） |
| 到达目标（`~reach_tol`） | 悬停保持，等新目标 |

悬停不做高度夹取（贴地等目标时不会被 `~min_z` 夹成"擅自起飞"）；
导航 setpoint 高度夹在 `[~min_z, ~max_z]`，XY 硬夹在场地边界内。

**悬停锚定（#13）**：进入安全保持（SAFE_HOLD/超时/失锁/到点等）时，把位置与航向
**冻结在进入时刻的锚点**，之后逐拍发同一 setpoint，位置闭环主动把漂移拉回锚点；
不再逐拍追随当前位姿（那会让 setpoint 跟着漂、无拉回力）。恢复导航或收到新目标时清除锚点。

**观测偏航扫描（#13/#47）**：仅 `GATE_ALIGN` / `RING_ALIGN` 且 `cmd.reached=true` 时启用。
以进入精确状态时冻结的中心航向为 0，按三角轨迹从中心向正侧、再到负侧并返回；
默认 `±60°`、`20°/s`，覆盖两侧各 60° 用一个扫描周期。位置、高度和水平/垂直速度
保持在观测点。新 goal、任务状态变化、离开 reached 或任何安全悬停路径都会停止扫描。
`GATE_CROSS` / `RING_CROSS` 永远不扫描。

## 算法

`scripts/apf_core.py`（纯数学，零 ROS/numpy 依赖）：

1. **引力**：指向目标，局部线性、远处限幅（`att_max`）。
2. **斥力**：柱子按到柱面距离、墙体按到盒面距离，经典 APF
   `eta*(1/d - 1/rho0)/d²`，截断 `rep_max`；z 不重叠（柱顶/墙顶以上）不产生斥力。
   **GNRON 修复（#11 首门对齐 + 首门穿越）**：目标贴近障碍时衰减其斥力，使目标可达——
   否则斥力顶住引力，把机体卡在伪平衡点。两类障碍分别按邻近度衰减：
   - **柱子**：机体到目标三维距离 `dist_ag<rho0` 时 ×`min(1,(dist_ag/rho0)^rep_goal_decay)`，
     目标远柱时因子=1，柱区避障间距完全不变。
   - **墙体**：目标到墙盒面距离 `d_goal_wall<rho0` 时 ×`min(1,(d_goal_wall/rho0)^rep_goal_decay)`。
     首门对齐目标 y=1.5 距正侧墙缘 y=1.1 仅 0.4 m（经典 APF 卡 ~0.38 m）；首门穿越目标在
     开口中心 y=1.5、门平面 x≈8.51，若按机体-目标总距离衰减，x 方向距离会掩盖 y 近墙，
     机体被顶在开口上缘 y≈1.877（iris 碰撞盒半宽 0.235 撞门墙边缘、真值 x 停滞 ~8.27）。
     按目标-墙邻近度衰减后 y 收敛 ~1.665，越门 y≈1.68 净空开口 y[1.1,2.0]。
   `rep_goal_decay=0` 关闭该衰减（退回纯经典 APF）。
3. **场地边界**：距边界小于 `bounds_margin` 时向内线性回复力（限幅）。
4. **柱子切向**：目标方向投影到垂直斥力轴，选更靠近目标的一侧绕行（破除共线死锁）；
   只对前进方向上的柱子生效。
5. **墙体绕行**：仅当"无人机→目标"直线段穿过墙盒（2D slab 判定）才施加
   **恒定滑动力** `wall_slide_gain * att_max`（> att_max，保证滑到墙端而不是
   停在伪平衡点）；方向取"目标所在侧 / 更近的墙端"，绕过后自动撤销。
6. **卡死逃逸**：`stuck_time` 窗口内无实质前进且仍在障碍影响范围 → 翻转退化
   切向方向、切向增益 ×`escape_gain`、斥力 ×`escape_rep_scale`，持续 `escape_time`。
7. **近距安全层（#80）**：先算 `柱心距-radius-body_half_width` 的机体碰撞包络净距。
   `near_slow_surface` 内线性压低 APF 速度；进入 `near_stop_surface` 后删除朝柱心的
   速度分量，只允许不超过 `near_stop_speed` 的切向/离开分量，避免刹停后无法脱困；
   柱心距 <0.15 m 时直接零水平速度。该层不改变柱心、柱面或 APF 斥力的定义。
8. **速度**：水平合速度限幅 `v_max`（低速状态用 `speed_limit` 覆盖），再应用近距安全层；z 单独限幅。
9. **到点判据（#11 互锁修复）**：水平误差 ≤`reach_tol`（0.25）**且** |z 误差| ≤`reach_tol_z`
   （0.10）才判到点悬停。原三维 `dist≤reach_tol` 在水平已到位（0.054 m）但 z 误差
   0.215 m 时即判到点停 vz，与集成状态机 z≤0.15 才进 GATE_CROSS 互锁致机体不动；
   拆分后 z 继续收敛到 ≤0.10（紧于集成 0.15 留裕度）。

## 静态墙体与场地边界默认值（契约 §6 由本包参数负责）

x 范围与留口按 `docs/task-breakdown.md` §3.1 区域划分；y 范围按上游 SDF 实际
墙中心换算（`y_map = y_world + 4`，墙厚 0.2 m、高 2 m；PR #36 评审同步）：

| 墙 | map x | map y | 来源 |
| --- | --- | --- | --- |
| 避障区↔跳关通道 | 0.5 ~ 6.5 | -2.2 ~ -2.0 | SDF 墙中心 world y=-6.1，过渡区 x 6.5~7.5 留口 |
| 穿环区↔跳关通道 | 7.5 ~ 11.5 | -2.2 ~ -2.0 | 同上，过渡区 x 11.5~12.5 留口 |
| 穿门区↔穿环区 | 7.5 ~ 11.5 | 0.9 ~ 1.1 | SDF 墙中心 world y=-3 |

场地边界：`x ∈ [-0.5, 16.5]`，`y ∈ [-4, 4]`。
**上游地图若改动，这些参数必须同步**（走接口 issue，不跨包读源码常量）。
门/环结构本身不建模：精确通过由 mission_control 给目标 + 低速状态完成。

## 文件

```
scripts/apf_core.py        纯数学 APF（柱/墙/边界/切向/逃逸）
scripts/avoidance_node.py  ROS 节点（状态感知、超时悬停、唯一 setpoint 流）
scripts/mock_inputs.py     开发 mock（normal/empty/invalid/stop 四类语义）
scripts/selfcheck.py       集成自检（真实 ROS 传输，逐项 PASS/FAIL，#11 首轮联调）
launch/avoidance.launch    单独启动，全部参数暴露为 arg
launch/selfcheck.launch    一键自检（avoidance_node + selfcheck，仅需 roscore）
tests/test_apf_core.py     44 项核心单测
tests/test_avoidance_node.py  72 项节点契约单测（ROS 桩，无 roscore）
tests/test_selfcheck.py    26 项自检单测（判定函数 + mock 消息 + 投递 wiring）
tests/test_layout_regression.py  上游 100 布局 × 5 航线离线回归
tests/ros_stubs.py         最小 ROS 桩
```

## 构建与运行（标准 VM，见根 AGENTS.md 环境节）

```bash
catkin_make && source devel/setup.bash --extend

# 单独启动避障节点（联调时由 mission_control/bringup.launch 接入）
roslaunch planning_avoidance avoidance.launch

# 没有感知/状态机时用 mock 独立验证（真 mavros 在跑时 publish_pose 必须 false）
rosrun planning_avoidance mock_inputs.py _mode:=normal _publish_pose:=true
rosrun planning_avoidance mock_inputs.py _mode:=invalid   # 应立即悬停
rosrun planning_avoidance mock_inputs.py _mode:=stop      # 5 s 后停发 → 超时悬停

# 单测（不需要 roscore / gazebo）
python3 src/planning_avoidance/tests/test_apf_core.py
python3 src/planning_avoidance/tests/test_avoidance_node.py
python3 src/planning_avoidance/tests/test_selfcheck.py
python3 src/planning_avoidance/tests/test_layout_regression.py
```

### 集成自检（#11 首轮联调，一条命令）

```bash
# 仅需 roscore，不需要 mavros / Gazebo / 其他方向的包。
# 自检自己发布 mock 位姿，**不要在真实 mavros 运行时使用**。
roslaunch planning_avoidance selfcheck.launch
```

逐项验证并打印 PASS/FAIL：有效障碍绕行、有效空列表照常飞、近距 0.3 m 制动、
valid=false 悬停、
障碍超时悬停、SAFE_HOLD 保持、GATE_CROSS 低速、**输入中断/恢复（#46：正常绕行→
valid=false 悬停→恢复 valid=true 重新绕行）**。全部通过退出码 0，任一失败 1；
结果日志写入 `/tmp/avoidance_selfcheck.log`（路径在输出末尾打印）。

### VM bag 回放（真实位姿链路，待 VM 执行）

公共样本 `seed42-livox.bag`（GitHub Release `m2-sim-data-v1`，约 51 MB，
151 帧 Livox + 450 条 MAVROS 位姿 + TF，出生点静态样本，SHA-256 见 #9）：

```bash
# 终端 1：避障节点（不发布 mock 位姿，用 bag 的真实 /mavros/local_position/pose）
roslaunch planning_avoidance avoidance.launch
# 终端 2：回放（--clock 配合节点 use_sim_time；bag 无 /pointcloud/obstacles，
#         障碍语义仍需 mock 或点云包回放，见 #8）
rosbag play --clock seed42-livox.bag
```

bag 仅含原始 `/livox/lidar` 与位姿，**不含** `/pointcloud/obstacles`、
`/mission/goal`、`/mission/state`；它验证位姿订阅与出流，障碍三态用自检/mock 覆盖。

布局回归数据源是上游 `airhust_complete_mission/scripts/pillar_layouts.json`
（**仅测试数据**，节点运行时不读其他包任何文件）；找不到自动跳过，
可用环境变量 `AIRHUST_PILLAR_LAYOUTS` 指定路径。

## 参数表（rospy 私参 / launch arg）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| ~setpoint_rate | 30 | 输出频率，低于 20 自动抬到 20（契约） |
| ~lead_time | 0.35 | 位置 setpoint = 当前位姿 + v×lead |
| ~min_z / ~max_z | 0.3 / 1.8 | 导航高度夹取（悬停不夹） |
| ~pose_timeout | 0.5 | 契约 §5 |
| ~obstacle_timeout | 0.5 | 契约 §5 |
| ~state_timeout | 2.0 | 契约 §5 |
| ~v_max / ~vz_max | 0.8 / 0.4 | 水平 / 垂直速度上限 m/s |
| ~low_v_max | 0.3 | 低速状态上限 |
| ~low_speed_states | GATE_CROSS,RING_CROSS | 逗号分隔 |
| ~precise_yaw_states | GATE_ALIGN,GATE_CROSS,RING_ALIGN,RING_CROSS | 偏航冻结状态（#13），逗号分隔 |
| ~cross_yaw_states | GATE_CROSS,RING_CROSS | 使用固定通过轴航向的状态 |
| ~cross_yaw | 0.0 | 门/环精确穿越机头航向，默认沿 map `+x` |
| ~yaw_freeze_dist | 0.6 | 导航近目标偏航冻结距离 m |
| ~align_yaw_scan_limit_deg | 60 | 观测点偏航扫描半幅；0 关闭，最大 180 |
| ~align_yaw_scan_rate_deg | 20 | 扫描三角轨迹角速度，度/秒；0 关闭 |
| ~hold_predict_time | 0.3 | SAFE_HOLD 预测锚定刹车时间 s（#108）：锚点=当前位姿+速度×该值，抵消入场动量过冲；0 关闭 |
| ~hold_predict_max | 0.4 | 预测锚定水平偏移钳位 m（#108） |
| ~hold_latch_radius | 1.0 | 锚点闩锁半径 m（#108）：重入 SAFE_HOLD 时当前目标与位姿距首锚点均≤该值视为同一 passage episode，恢复首锚点止累积走锚；目标远离锚点（换 passage）清除。兼容 mission_control 越窗/恢复重发 goal=当前位姿（#109 评审修复） |
| ~walls | 见上表 | "xmin,xmax,ymin,ymax[,zmin,zmax];…" |
| ~bounds | -0.5,16.5,-4,4 | 场地边界 |
| ~bounds_margin | 0.3 | 边界回复力作用距离 |
| ~bounds_hard_margin | 0.05 | setpoint 硬夹取余量 |
| ~k_att / ~att_max | 1.0 / 1.0 | 引力增益 / 限幅 |
| ~rho0 / ~eta / ~rep_max | 1.2 / 0.5 / 1.5 | 斥力影响半径 / 增益 / 限幅 |
| ~k_tan / ~tan_band / ~tan_align | 0.6 / 1.0 / 0.15 | 柱子切向 |
| ~wall_slide_gain | 1.2 | 墙体滑动力 = 该值 × att_max |
| ~rep_goal_decay | 2.0 | GNRON 斥力衰减指数（0 关闭）：柱按机体-目标距离、墙按目标-墙面距离，#11 目标近墙可达 |
| ~z_margin | 0.15 | z 重叠余量 |
| ~reach_tol | 0.25 | 水平到点容差 |
| ~reach_tol_z | 0.10 | 高度到点容差（独立分量，#11 防三维到点截断 z 收敛互锁）|
| ~body_half_width | 0.235 | iris 平面碰撞盒半宽；近距净距从柱面再扣除该值 |
| ~near_stop_surface | 0.10 | 机体包络到柱面净距的硬制动阈值；允许低速切向/离开 |
| ~near_slow_surface | 0.65 | 机体包络到柱面净距的线性限速起点 |
| ~near_stop_speed | 0.15 | 硬制动区内切向/离开速度上限；柱心距 <0.15 m 时水平速度归零 |
| ~near_obstacle_memory | 0.35 | 近邻观测短时记忆；仅 CROSS_OBSTACLES，按接收时刻计，且不超过障碍超时 |
| ~stuck_time / ~stuck_eps | 3.0 / 0.15 | 卡死窗口 / 最小前进量 |
| ~escape_time / ~escape_gain / ~escape_rep_scale | 1.5 / 2.5 / 0.5 | 逃逸 |
| ~bounds_gain / ~bounds_max | 1.0 / 0.8 | 边界回复力 |
| ~obstacles_topic 等 6 个 | 契约默认 | topic 重映射 |

### #80 近距参数依据

- `~body_half_width=0.235` 沿用本 README 历次整机分析使用的 iris 平面碰撞盒半宽；
  安全层按柱心径向半宽近似。净距计算顺序为
  `max(0, 柱心距 - radius - body_half_width)`，不会把柱心误当柱面。
- `~near_stop_surface=0.10 m` 是机体包络到柱面的剩余净距。对半径 0.1 m 的柱子，
  开始硬制动的柱心阈值约 `0.435 m`，覆盖 #80 的 0.302/0.3155/0.405 m 近邻记录；
  任一柱心距 <0.15 m 时无条件零水平速度。
- `~near_slow_surface=0.65 m` 仍在现有 `rho0=1.2 m` 斥力区内，给 APF 约 0.55 m
  的连续限速过渡区；默认 30 Hz 控制层每 33 ms 刷新，10 Hz 感知一帧最长 0.1 s，
  过渡区足以避免 0.8 m/s 常速直接穿过硬区。
- `~near_stop_speed=0.15 m/s` 只允许柱面切向/离开运动，便于低速脱困，约为正常
  `v_max=0.8 m/s` 的 19%。
- `~near_obstacle_memory=0.35 s` 覆盖 10 Hz 下的连续 3 帧空结果，并包含要求的
  0.15–0.25 s 输出延迟；仍小于 `obstacle_timeout=0.5 s`，参数超限时自动夹到输入超时。
  记忆只用于 CROSS_OBSTACLES 控制安全，不写回或改变 `ObstacleArray.valid` 语义。

## 验证程度（如实，按根 AGENTS.md 要求）

本机（Windows，无 ROS）已跑通：

- `test_apf_core.py`：**44 项通过**（引力/斥力/限幅/z 判定/切向/逃逸/墙/边界/20 组随机柱列，
  #80 近距 0.3 m 柱心限速、碰撞包络内零水平速度、柱半径影响净距，
  及 #11 GNRON 目标近墙可达性：首门对齐经典力平衡陷阱复现、修复后单步收敛与闭环到位、远目标斥力不变；
  首门穿越开口边缘伪平衡复现、修复后越门碰撞盒净空开口 y[1.1,2.0]、闭环到门外目标；
  及 #11 到点口径互锁：宽高度容差复现 z 截断、修复后 z 继续收敛与闭环到位、水平容差不变）。
- `test_avoidance_node.py`：**72 项通过**（valid 语义、四类输入、超时、锁存目标、
  低速、状态保持、type_mask、ENU 直发、边界夹取、**从不创建服务代理**，
  #13 精确阶段偏航冻结/近目标冻结/悬停锚定抗漂移，
  #13/#47 观测点正反向扫描/±边界反转/位置保持/状态与 goal 取消/无目标，
  #46 障碍输入中断→恢复→续航，及 #80 近距制动、0.2 s 延迟空列表记忆、
  memory 过期恢复、0.6 s 延迟按超时悬停、近邻重新出现/绕行恢复、CROSS-only 作用域）。
  默认 ±60°/20°/s 的 0.5 s 采样序列：`0,+10,+20,+30,+40,+50,+60,+50,+40...°`。
- `test_selfcheck.py`：**26 项通过**（判定函数边界、mock 消息 center 字段/valid 语义、
  0.3 m 近距 mock、桩投递 wiring 下三种输入真实驱动节点，及 #46 输入中断/恢复三段 wired 验证）。
- `test_layout_regression.py`：上游 **100 布局 × 5 航线 = 500/500 通过**，
  柱面最小间距 **0.327 m**、墙面最小间距 **0.377 m**，平均用时 11.8 s。
- 全部脚本 `ast.parse(feature_version=(3,8))` 通过；launch/package.xml XML 合法。
- import 审计：仅 `mission_msgs`（接口消息），无跨包模块 import。
- catkin devel 中继 import 机制已用真实 `script.py.in` 模板实测
  （`apf_core.py` 因此用 `install(FILES)` 而非 PROGRAMS，见 CMakeLists 注释）。

**构建验证**：`catkin_make` 与 `catkin_make run_tests` 已由 PR #36 的 CI 在
Noetic 验证通过（本机无 ROS，未在本机执行）。
**未执行**：`roslaunch`、真实飞行动力学、mavros ENU→NED 实际行为、
PX4 OFFBOARD 时序、seed 42 整机复飞——需在标准 VM 按上文命令复核。

## 已知限制

1. ENU→NED 统一由 MAVROS 完成；首次仿真需核对
   `/mavros/setpoint_raw/target_local` 回显与指令一致。
2. 墙体/边界是静态参数，上游地图改动需同步（接口 issue）。
3. 门/环结构不建模，精确通过依赖 mission_control 的目标与低速状态。
4. 只处理圆柱障碍（契约 §3.1），动态障碍不在 v1 范围。
5. 平面运动假设：从位姿四元数直接取 yaw（RP 很小）；大姿态机动下需改用 tf。
6. ALIGN 阶段默认冻结进入时航向；CROSS 阶段在对齐提交后固定沿 map `+x`
   的 `~cross_yaw=0`。门环几何若改为非 `+x` 轴，必须同步接口和该参数。
7. 近邻记忆默认 0.35 s，只覆盖 CROSS_OBSTACLES 的短时漏检；它不是永久障碍地图。
   记忆过期后的有效空列表仍按契约视为正常结果，持续近距离漏检需由感知链路修复。
8. 近距安全层用 `body_half_width` 的径向圆包络，未建模机体朝向相关的矩形对角；
   若后续出现侧向/斜向擦柱证据，应基于 TF 航向改用定向碰撞盒复核参数。
