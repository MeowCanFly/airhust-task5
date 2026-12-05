# mission_control

第五关最小任务状态机。生产节点为 `scripts/mission_node.py`，纯状态逻辑位于
`scripts/mission_state_machine.py`，接口严格遵循 `docs/interfaces.md`。
`scripts/mock_mission_input.py` 仅是 ROS 测试输入与服务 mock，不是生产节点，
不得与真实 MAVROS/感知发布者同时运行，也不会由生产 bringup 启动。
第一次阅读代码请先按 `docs/state-machine-guide.md` 的顺序阅读，不必从所有参数开始。
如果完全不了解 ROS 或状态机，直接按 `docs/defense-guide.md` 从零基础讲解、接口、
逐状态行为、失败恢复、测试和答辩问答阅读。

## 接口边界

节点只发布：

| Topic | 类型 | 规则 |
| --- | --- | --- |
| `/mission/goal` | `geometry_msgs/PoseStamped` | 新状态或目标变化时发布，`latch=true`，frame 为 `map`，不使用姿态时 `w=1` |
| `/mission/state` | `std_msgs/String` | 状态变化立即发布，并以 1 Hz 重复，`latch=true` |

节点订阅 `/mavros/local_position/pose`、`/mavros/state`、
`/mavros/setpoint_raw/target_local`、`/pointcloud/obstacles`、
`/vision/passage_targets` 和 `/vision/recognitions`。只调用
`/mavros/set_mode`、`/mavros/cmd/arming`、`/mavros/cmd/land`。
节点不发布 setpoint，不订阅 `/mission/qr_text` 或 Gazebo 真值，全部计时使用 ROS time。

点云输入停止或 `valid=false` 时，本节点在 `CROSS_OBSTACLES` 进入 `SAFE_HOLD`；
`planning_avoidance` 同时依据 `/mission/state` 执行安全悬停。`/mission/state`
连续 2 秒失效后的保持动作由 `planning_avoidance` 负责。

## 主线与异常

默认流程：

```text
INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES
     -> GATE_ALIGN -> GATE_CROSS（两道门依次执行）
     -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE
```

- `INIT` 要求 FCU 已连接、map 位姿有效、setpoint 反馈连续至少 1 秒，再请求并确认 OFFBOARD。
- 起飞/识别高度为 1.2 m；悬停计时只在位置误差处于容差内时累计。
- 完成 3 秒悬停后，先在 `x=0.5 m` 爬升到 2.0 m 的柱区巡航高度，再穿越到
  `x=6.5 m`。任务书柱高为 1.5 m，该高度为漏检和定位偏差保留约 0.45 m 的
  最低机体净空；APF 与点云输入检查仍全程有效。两个高度均由 launch 参数覆盖。
- 门使用固定 ID 1、2，只有当前门完成后才切换 ID。可选 `passage_mode:=ring`，环固定 ID 1。
- 首门 `GATE_ALIGN` 在视觉流有效但尚未跟踪到门时，先前往首观测点。观测点默认
  `(8.05, 2.50, 1.60)`；当地图包发布 `/mission_layout/gate1`（map 系单参数 dict，
  见 docs/interfaces.md）时，观测点自动取 `(gate1_x - gate1_observe_offset_x, gate1_y, 1.60)`，
  使观测距离对不同 seed 的门位置保持一致。dict 必须带本轮 roslaunch `run_id`；
  参数未出现、非法或属于旧启动时回落固定值，行为不变。
  第一门越线后，gate/2 尚未跟踪时先前往第二门观测点
  `(10.48, 2.50, 2.28)`。若一个观测点连续 6 秒没有目标，状态机按任务书固定的
  1 m 门道间距搜索 `y=1.50`、`2.50`、`3.50 m`，再在第二高度重扫三条门道
  （首门 1.60→2.28 m，第二门 2.28→1.60 m）；布局模式下从实际门道出发，
  仍只访问这三条合法门道。搜索只使用几何航点与登记的布局参数，不读取
  Gazebo 或视觉真值。六个航点均耗尽后进入 `SAFE_HOLD`。两道门都必须完整 XYZ 到点，并取得新鲜
  `visible=true` 的当前门目标，才允许继续精确对齐。这些点来自 #13 的定点验证，
  不读取 Gazebo 真值。两道门的 `GATE_ALIGN` 高度均为 1.60 m；对齐完成后锁存门中心
  与该高度，`GATE_CROSS` 不再因近平面 `visible=false` 改写位置。
- 搜索途中若当前门已连续取得 `visible_cycles` 个新鲜可见周期，但飞机尚未到达当前
  搜索点，可将下一次观测点的 y 改为该目标命中的合法门道并重置观测计时/可见计数；
  仍必须完整 XYZ 到达该观测点并重新取得连续可见周期，才允许锁存和对齐。该提示只
  选择三条任务书合法门道，不直接提交穿门中心，也不绕过三维到位判据。
- 首门观测点到位按完整 XYZ 容差判断：水平误差必须进入 `position_xy_tolerance`，且高度
  误差进入 `position_z_tolerance`；仅越过观测点 x 不算到位，必须同时满足 y 与 z 容差。
  首次可见不会提前提交；连续
  `gate1_visible_cycles=3` 个不同时间戳的可见观测（5 Hz 下约 0.6 s）。
  首次满足条件后锁存门中心、水平位置和对齐高度，再移动到门前固定对齐点；进入该
  commit 后不再要求持续可见，视觉数组失效/超时仍进入 `SAFE_HOLD`。首门精确对齐目标
  高度由 `gate1_align_z` 指定，默认 1.60 m；到点后完成有界穿越，第二道门同样适用。
- 首门搜索阶段可把“目标缺失”或 `visible=false` 视为“当前没有可用于精确通过的门位姿”，
  继续按固定几何航点搜索；禁止使用历史门位姿对齐或穿越。输入超时/无效仍直接进入
  `SAFE_HOLD`。当前六点候选均耗尽后同样进入 `SAFE_HOLD`。
- 对齐点位于目标 map `-x` 方向，穿越点位于目标 map `+x` 方向，与目标局部 `+x` 主线一致。
- 两道门都会在对齐到位时保存门中心。穿越中门已离画后，若 MAVROS 位姿确认机体
  越过门中心、横向和高度误差在既有容差内，同时 passage 输入仍新鲜有效，
  第一道门切到 gate/2，第二道门切到 `QR_INSPECT`。仅横移越过门平面还不能触发交接。
- 门尚未锁定时，完整 XYZ 到达观测点后允许短暂 `visible=false` 原地等待，避障可执行
  有界偏航扫描。每个航点连续无目标超过 `gate_observation_search_timeout` 后，
  按固定门道几何移动到下一条搜索航点；六个航点都耗尽才进入 `SAFE_HOLD`。
  未到当前搜索航点前失锁仍立即停止。
- `ALIGN` 尚未提交时门环不可见、输入超时或消息无效则撤下目标并 `SAFE_HOLD`。
  稳定观测提交后，只移动门前固定对齐点；视觉数组仍须持续有效/新鲜。
  `CROSS` 使用锁存中心沿 `+x` 前进固定距离；横向超过 0.35 m 或高度超过既有容差
  立即安全悬停。#103。越窗后放弃旧锁存，在当前安全位置 `SAFE_HOLD`；只要 passage
  流仍新鲜有效，恢复即返回当前门的 `GATE_ALIGN`，由正常观测点与六点几何搜索重新
  找门、锁存和穿越，不从窗外位置直接续走。流本身超时/无效仍保持 SAFE_HOLD，持续
  15 s 后 ABORT。
- QR 必须在二维码上方以不同图像时间戳连续出现 3 个有效周期；空数组会中断连续计数，但属于正常输入。
- `PAD_SEARCH` 依次访问三个候选点，只有 `pad:<QR类别>` 能进入 `PAD_APPROACH`。
- `PAD_SEARCH` 和 `PAD_APPROACH` 都要求候选标签落在三个已知图片点之一的
  `pad_match_tolerance` 内。进入接近阶段后，区外同名误检不能改写目标或触发降落。
- 进入 `LAND` 前，最新识别周期必须再次包含类别匹配且未超时的图片。
- `SAFE_HOLD` 恢复后通常回到原状态。FCU 断连、位置跳变、连续服务失败或持续不可恢复输入进入 `ABORT`。
- `ABORT` 在 FCU 仍连接且已解锁时请求降落，否则记录无法执行降落的原因。`DONE` 只在着陆高度持续稳定后进入。
- `RETURN_CORRIDOR` 仅保留状态名；`return_corridor_enabled=true` 会被明确拒绝，不会静默开启加分流程。

## 参数

契约默认值：`pose_timeout=0.5`、`obstacle_timeout=0.5`、`passage_timeout=0.6`、
`recognition_timeout=0.6`、`setpoint_min_duration=1.0`、`hover_duration=3.0`。
以下新增阈值全部是 `mission_control` 私参，需在 SITL 中调参并在验证记录中说明：

| 参数（默认值） | 依据 / 用途 |
| --- | --- |
| `update_rate_hz` (20.0) | 状态检查频率；不发布底层控制指令 |
| `setpoint_max_gap` / `setpoint_timeout` (0.5 / 0.5 s) | 判断 20 Hz 以上的 setpoint 反馈是否连续/存活 |
| `fcu_state_timeout` (1.0 s) | 避免依据陈旧的 FCU 连接和模式状态继续动作 |
| `fcu_action_timeout` (5.0 s，bringup 为 12.0 s) | OFFBOARD 或解锁请求未被状态反馈确认时终止；bringup 覆盖值覆盖 PX4 SITL 启动期 |
| `service_retry_interval` / `service_max_failures` (1.0 s / 3，bringup 最大失败数为 10) | 限制服务重试频率，连续失败转入 ABORT；bringup 允许 PX4 完成 home/EKF 初始化 |
| `position_xy_tolerance` / `position_z_tolerance` (0.25 / 0.15 m) | 起飞、悬停、对齐和接近共用的初始工程容差 |
| `passage_align_distance` / `passage_cross_distance` (0.8 / 0.8 m) | 对齐距离落在视觉已采样的门前 0.5–1.0 m 区间；穿越距离待闭环调参 |
| `passage_cross_lateral_tolerance` (0.35 m) | 对齐后穿越的横向窗口；覆盖门区静态推力造成的实测约 0.29 m 瞬态偏差，超过即悬停 |
| `obstacle_climb_x` / `obstacle_cross_height` (0.5 / 2.0 m) | 在进入柱区前完成高度转换；高于任务书 1.5 m 柱顶并按 0.10 m 高度容差保留约 0.35 m 最坏净空 |
| `gate1_observe_x/y/z` (8.05 / 2.50 / 1.60 m) | seed 42 实飞验证的首门观测点（布局参数缺失时的回落值）；2.20 m 会让下降过程快速失锁 |
| `gate1_observe_offset_x` (0.56 m) | 布局模式下首门观测点与门面 map x 的相对距离，来自 seed 42 已验证观测距离；读到原子参数 `/mission_layout/gate1`（当前 run ID/frame/数值/门道校验通过）后观测点取 `(gate1_x - 0.56, gate1_y, gate1_observe_z)`；读不到时回落上行的固定值，非法时整体拒绝并记录 warn 日志、不与默认值混用；观测点切换与搜索航点切换都会清空可见周期计数 |
| `gate2_observe_x/y/z` (10.48 / 2.50 / 2.28 m) | 首门越线后 gate/2 未入画时的接近点，来自门 2 隔离段验证 |
| `gate1_align_z` (1.60 m) | #11 视觉组 0673a47 实飞低位失锁对照：保持实测航向时机高 1.60 m 为 12/12 可观测；只改首门 GATE_ALIGN 目标高度，穿越高度仍需实飞验证 |
| `gate2_align_z` (1.60 m) | 第二门观测点降到 2.28 m 后先在 1.60 m 对齐；穿越沿用锁存对齐高度 |
| `gate1_visible_cycles` (3) | 首门精确对齐与 SAFE_HOLD 恢复的连续可见帧数；仅计不同时间戳，避免短暂可见引起抖动 |
| `gate2_visible_cycles` (3) | 第二门观测点到位后的连续可见帧数；只计不同时间戳 |
| `gate_observation_search_timeout` (6.0 s) | 每个几何搜索航点允许原地偏航搜索的最长连续无目标时间 |
| `gate_search_lane_offset` (1.0 m) | 中心门道到左/右门道观测点的横向偏移；按任务书三种门道间距配置 |
| `gate1_search_z` / `gate2_search_z` (2.28 / 1.60 m) | 第二遍门道搜索高度；覆盖远门视野与同一门道的中/低高度复核 |
| `avoidance_max_z` (2.3 m) | bringup 覆盖避障既有 `max_z`，使 2.2 m 观测高度可达；不改变门中心穿越目标高度 |
| `low_speed_states` (GATE_CROSS,RING_CROSS) | bringup 透传给避障同名 launch arg；默认与避障包一致，不改变状态集合 |
| `avoidance_low_v_max` (0.20 m/s) | bringup 向精确穿越阶段透传的限速；降低随机门区静态推力造成的横向瞬态 |
| `pad_search_dwell` (1.0 s) | 每个候选点至少等待若干个 5 Hz 识别周期 |
| `pad_match_tolerance` (0.8 m) | 匹配图片中心必须落在三个已知候选点之一的容差内，防止二维码或其他区域误标触发错误降落 |
| `land_ground_z` / `land_stable_duration` (0.15 m / 1.0 s) | 用 map 相对高度和持续时间确认接地 |
| `land_timeout` (20.0 s) | 防止降落流程无限停留 |
| `safe_hold_abort_timeout` (默认 5.0 s；bringup 15.0 s) | 持续不可恢复输入最终进入 ABORT；bringup 给门区短暂失锁恢复留出窗口 |
| `safe_hold_recovery_dwell` (默认 0.0 s；bringup 2.0 s) | SAFE_HOLD 恢复去抖：所有恢复输入须连续保持清晰达到该时长才允许切回原状态，期间任一输入重新失锁即重置计时；抑制视觉时断时续下的 GATE_CROSS↔SAFE_HOLD 振荡（seed 2026 #11）——每次重入都会以当前漂移位姿重新锚定，振荡循环在累积走锚。0.0 保留旧行为（单帧恢复） |
| `max_position_jump` / `max_position_speed` (1.0 m / 5.0 m/s) | 检测 map 重置；容许距离取固定阈值与速度约束的较大值 |
| `passage_mode` (`gate`) | `gate` 或 `ring`；默认穿门 |
| `return_corridor_enabled` (`false`) | 第一版禁用，设为 true 会拒绝启动 |

## 构建与测试

```bash
catkin_make
catkin_make run_tests_mission_control
catkin_test_results
```

无 ROS 的纯逻辑回归可直接运行：

```bash
python3 src/mission_control/test/test_state_machine.py
```

测试覆盖正常主线、空结果、输入停止、无效数据、QR 三周期、图片类别匹配、
LAND 前时效复核、门环失锁、三门道几何搜索及耗尽、SAFE_HOLD 恢复、ABORT、服务失败、状态集合、
两个 latch 发布口及禁止发布 setpoint 的静态边界。`test_evaluation_contract.py`
另外检查 bringup 一次性接入、seed 透传、运行依赖声明、Livox `always_on` 和首选模型文件。

## 仿真接入

```bash
roslaunch mission_control bringup.launch gui:=false          # 每次随机布局
roslaunch mission_control bringup.launch seed:=42 gui:=false # 可复现
# 依次单独运行 seed 7、2026；不要并行启动多个 Gazebo。
```

`bringup.launch` 默认启动地图、视觉、点云、避障和任务状态机。点云通过包内
`pointcloud.launch` 加载配置，避障通过 `avoidance.launch` 保持唯一 setpoint 发布链。
完整飞行仍须在 VM 做实时验证，先运行 seed 42，通过后再扩展到其他 seed。

干净克隆的验收终端还必须具备 Noetic、MAVROS、PX4 SITL/Gazebo、Livox 插件与
`livox_ros_driver2` underlay，以及视觉 `requirements*.txt` 中的 Python 依赖。仓库已提交
`pad-yolo26n.onnx` 和带 `<always_on>true</always_on>` 的 Livox 模型覆盖；
`mission.launch` 将包内 `models` 放在 `GAZEBO_MODEL_PATH` 首位。Livox 插件仍从
`$HOME/PX4-Autopilot/Tools/simulation/gazebo/sitl_gazebo/models/livox_mid360/mid360.csv`
读取扫描表，这是标准 VM 的显式运行前置条件。

实时 headless 验证前须确认 `/livox/lidar` 持续出帧。`airhust_complete_mission/models`
已提供带 `<always_on>true</always_on>` 的 `livox_mid360` 模型覆盖，`mission.launch`
会将其置于 `GAZEBO_MODEL_PATH` 首位。若未出帧，应检查模型搜索路径、插件加载和
PX4 `mid360.csv` 环境，不能用 mock 数据替代实时验收。

视觉接近门平面时仍可能短暂失锁。最终逻辑只允许在完整 XYZ 到安全观测点并取得
连续 3 个不同图像 stamp 后锁存中心，再沿锁存中心完成一次固定距离、横向/高度受限的
穿越；passage 流本身超时或 `valid=false` 仍进入 `SAFE_HOLD`。越出穿越窗口时撤下旧
中心，安全恢复后回到 `GATE_ALIGN` 重新搜索，不允许使用任意历史门位姿继续飞。

每次验收都从新进程启动，并使用独立日志。正常结束后按 `Ctrl-C` 关闭本次
`roslaunch`，确认 Gazebo/PX4 已退出后再启动下一个 seed：

```bash
mkdir -p ~/airhust_data/integration
roslaunch mission_control bringup.launch seed:=42 gui:=false \
  2>&1 | tee ~/airhust_data/integration/seed42.log
readlink -f ~/.ros/log/latest
grep -E 'LAYOUT seed=| -> |SAFE_HOLD|MISSION ABORT' \
  ~/airhust_data/integration/seed42.log
```

最终生产代码基线为 `ef1e4fb`，最终整机候选为 `b8afaae`；两者生产代码一致。核心
seed 42、7、2026 三轮均 `INIT -> DONE`，完成时间为 69.60、73.50、75.45 s；
seed 2 原始相机架次也在 92.85 s 到达 `DONE`。`#12` 的 10-seed 扩展未完成。
最终文档收尾时本工作区重新执行状态机 61/61、启动契约 6/6；VM 包级 mission_control
67/67。`cdda418` 的 258 tests、47/47 和旧落点/净空数字只作为历史证据。
`seed` 默认值为 `-1`：生成器会从系统随机源选择并记录实际正整数种子；显式传非负
`seed:=N` 才固定布局。评测证据必须记录日志中实际 `LAYOUT seed=...` 原文。

当前契约没有规划健康或控制失败的专用反馈。本版只能通过 setpoint 反馈、FCU 模式/
解锁状态和服务结果间接判断；若需要报告轨迹跟踪发散等内部失败，应另行发起接口评审。
同理，map 原点没有世代号或重置事件，本版只能检测位置跳变，无法识别所有静默原点重置。
