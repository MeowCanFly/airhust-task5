# mission_control 验证记录

> **阅读说明：** 本文按时间顺序保留历史候选、失败架次和中间测试数字，不应从头挑一个
> “47/47”“50 tests”或“cdda418 258 tests”当作最终结论。面向答辩的最终口径是：
>
> - 最终生产代码基线 `ef1e4fb`，最终整机候选 `b8afaae`，生产代码一致；
> - 当前文件重新执行状态机 61/61、启动契约 6/6；
> - 最终候选核心 seed 42/7/2026 为 3/3 DONE，另有 seed2 原图 PASS；
> - `cdda418` 及更早的落点、净空、总测试数只作为历史证据；
> - 10-seed、门+环双项、#80 近柱零回波和 #47 全部受控实验仍未关闭。
>
> 文件末尾“稳定途中提示”“越窗保持后允许空 passage 流回到搜索”和
> “最终三 seed”段落优先于早期中间记录。

## 自动测试

2026-12-05 评审就绪审计，本地 Windows Python 3.14.7 执行纯逻辑检查：

```bash
python src/mission_control/test/test_state_machine.py
python src/mission_control/test/test_evaluation_contract.py
python -m py_compile src/mission_control/scripts/*.py src/mission_control/test/*.py
```

结果：状态机与接口边界 47/47 通过，新增验收契约 6/6 通过，合计 53/53；
上游随机 seed 选择 2/2。Linux VM 全工作区 `catkin_make run_tests` 为
258 tests、0 errors、0 failures、0 skipped。
覆盖候选区外同名图片在 PAD_APPROACH 中不得改写目标或触发降落，以及 bringup 一次接入、
seed 透传、运行依赖声明、Livox `always_on` 和首选 ONNX 文件存在性。Python 编译与
launch/SDF XML 解析通过。

同日再把该工作区复制到 Linux VM 的独立临时目录，按标准 Noetic/PX4 环境执行：

```bash
catkin_make -j2
source devel/setup.bash --extend
catkin_make run_tests_mission_control -j2
catkin_test_results
roslaunch --nodes mission_control bringup.launch seed:=42 gui:=false interactive:=false
```

前一轮中间候选的全工作区 `catkin_make` 通过；mission_control 为 50 tests、
0 errors、0 failures、0 skipped；`roslaunch --nodes` 成功解析并列出 PX4/SITL、Gazebo spawn、MAVROS、
`mission_spawner`、视觉、点云、避障和任务状态机各一个入口。该轮没有启动 Gazebo，
因此不构成完整任务 ROS mock 或实时仿真通过。随后在确认没有 `gzserver` 运行的前提下执行
`catkin_make run_tests -j2 && catkin_test_results`，全工作区汇总为 250 tests、
0 errors、0 failures、0 skipped；其中包含点云 C++ gtest、视觉/点云 rostest 和避障回归。

2026-12-01，在当前工作树使用 Python 3.8.16 执行：

```bash
python3 src/mission_control/test/test_state_machine.py
```

结果：30 项通过。覆盖正常穿门主线、空识别、重复时间戳、识别/门环/点云输入停止、
无效识别和位姿、QR 连续三周期、PAD 类别匹配、LAND 前复核、门/环失锁、
SAFE_HOLD 恢复、FCU 断连、map 跳变、服务连续失败、16 状态集合及生产节点发布边界。
新增静态检查覆盖 mock 节点名、6 个输入 topic、3 个 MAVROS 服务、4 个场景、
PassageTarget 常量、禁用接口和三个脚本的 catkin 安装清单。
首门观测接近新增 4 项：未跟踪时接近观测点、到位仍需可见目标、visible=false 禁止接近、
视觉流超时禁止接近。
首门稳定性新增 2 项：实飞位姿下首次可见不得提前完成观测、恢复需要 3 个不同时间戳且重复
时间戳不计数。恢复与精确对齐共享连续观测计数。
精确对齐锁存新增 3 项（本轮本地已执行，输入 = mock 单测数据，seed 不适用）：完整 XYZ
到位且稳定可见后目标锁存，离开观测点不再回跳；失锁后必须重新取得 3 帧新鲜可见，
恢复后继续精确对齐；未满足完整 XYZ 时不得锁存。2026-12-04 本地 `python3
src/mission_control/test/test_state_machine.py` 共 33/33 通过，`py_compile`、
launch XML 与 `git diff --check` 通过。本轮未执行 `catkin_make`、ROS mock 或实时仿真。

2026-12-04 首门对齐高度对照：新增 `gate1_align_z=1.60 m`，依据 #11 视觉组 `0673a47`
架次的定点重采结果（保持实测航向时 1.60 m 为 12/12 可观测）。该参数只改首门
`GATE_ALIGN` 目标 z；首门观测点、`GATE_CROSS` 穿越高度、第二道门和方环不变。新增 1 项
门 2/环不受影响的回归，输入 = mock 单测数据，seed 不适用。本地 `python3
src/mission_control/test/test_state_machine.py` 共 34/34 通过。尚未执行 1.60 m 参数的
seed 42 整机实飞，穿越高度和安全间距仍需 VM 验证，不能记为通过。

2026-12-04 首门观测到位判据收紧：依据 #11 视觉组 `ceae903` 限速架次的实飞取证
（下发精确目标位姿 `(7.806, 1.905, 2.220)` 距观测点水平 0.644 m，超过 0.25 m 容差），
移除 `_gate1_observation_pending()` 里“x 越过 7.80 即放行”的分支；水平误差超出
`position_xy_tolerance` 时一律保持观测中，首次进入精确对齐必须通过完整 XYZ 到位。
锁存机制不变，`_reset_passage_visibility()` 不清除锁存，SAFE_HOLD 恢复后继续精确对齐。
新增 2 项回归：x 越过 7.80 但 y 超差不得放行；y 在容差内但 z 超差仍继续观测；
主线用例补齐观测点阶段。输入 = mock 单测数据，seed 不适用。本地 `python3
src/mission_control/test/test_state_machine.py` 共 36/36 通过。尚未执行 seed 42 整机
实飞，修复效果与穿门失锁仍需 VM 复验，不能记为通过。

2026-12-04 低速状态透传：`bringup.launch` 新增 `low_speed_states` arg，默认
`GATE_CROSS,RING_CROSS`（与避障包 `avoidance.launch` 默认值一致，不改变默认行为），透传给
避障的 include。依据 #11 避障与视觉组取证：把 `GATE_ALIGN` 纳入 0.30 m/s 低速状态能让首门
对齐段横向速度从 0.80 降到 0.30 m/s、减小坡度并利于门入画；此前集成侧 bringup 未透传该
arg，导致 `44502fe` 的默认条件 seed 42 复飞未能复现限速架次。该参数只作用于避障 launch，
不改避障源码、不改阈值、不改接口契约。本地仅执行 launch XML 解析与 `git diff --check`；
未执行 `catkin_make` 和 seed 42 实飞，限速对照效果待 VM 验证，不能记为通过。

2026-12-05 门间观测航线：新增首门 `gate1_observe_z=1.60 m` 和第二门观测点
`(10.48, 2.50, 2.28)`。seed 42 实飞表明 2.20 m 首门观测高度会在 34.650 s 失锁中止，
1.60 m 时首门于 42.052 s 完成越线并自动前往第二门观测区。Linux VM
`catkin_make -j2` 通过，`mission_control` 共 41/41 测试通过，GitHub CI 通过。第二门
只短暂得到 `visible=true`，仍不能记为整机通过。

2026-12-05 三门道几何搜索：视觉组在 `cb197bd` 对 seed 7 的默认首门观测点复测，
274 个 `GATE_ALIGN` 发布周期中真值投影门心可见 0 次，最多仅 3/8 角点擦边。该结果
表明固定中心门道无法覆盖随机门道。`mission_control` 现按任务书固定的 1 m 门道间距，
在当前候选门前方安全 x 位置依次搜索 `y=1.50/2.50/3.50 m`；每个点保留 6 s 原地
偏航观测，三点均无目标才 `SAFE_HOLD`。搜索只用几何参数和公开状态，不读取
`/gazebo/model_states`、`/mission/qr_text` 或视觉真值。纯逻辑回归已覆盖移动顺序、
侧门道发现后锁存和三点耗尽；真实效果仍须在 seed 7、2026、42 顺序复飞确认。

2026-12-05 柱区净空航线：针对 Livox 在近柱顶视角下可能连续数秒无回波的问题，
在仍要求障碍输入持续有效和保留 APF 的前提下，将柱区入口拆为两段：先从悬停高度
1.2 m 在 `x=0.5 m` 爬升到 2.0 m，再直行到 `x=6.5 m`。任务书柱高 1.5 m；按状态机
0.10 m 高度容差计算，最坏仍有约 0.35 m 中心净空。该改变没有改变
`ObstacleArray`、`valid` 或 setpoint 接口，也没有把“飞越柱顶”当作感知成功。
仍需整机确认爬升阶段不与柱区前缘发生接触，并确认门环观测从 2.0 m 下降的轨迹。

当前 Windows 环境没有 ROS/Gazebo，Agent 未执行 rostest 或完整仿真。
2026-12-02 用户在 Linux VM 执行 `catkin_make run_tests_mission_control` 和
`catkin_test_results`：24 tests，0 errors，0 failures，0 skipped。
2026-12-02 的 ROS mock 结果由用户在 Linux VM 执行并回报日志。随后已进行 seed 42 实时
Gazebo 联调，结果见下文；完整主线仍未通过。

## ROS mock 四场景

### VM 实测记录

| 场景 | 结果 | 用户回报的 VM 日志摘要 |
| --- | --- | --- |
| normal | 通过 | 两次 GATE_ALIGN/GATE_CROSS，QR 连续三帧，PAD_APPROACH -> LAND -> DONE |
| empty | 通过 | GATE_ALIGN -> SAFE_HOLD（gate/1 未跟踪）-> ABORT |
| stalled：recognitions | 通过 | QR_INSPECT -> SAFE_HOLD（Recognition input timed out）-> ABORT |
| stalled：pose | 通过 | TAKEOFF -> SAFE_HOLD（Map pose invalid or timed out）-> ABORT |
| invalid：all | 通过 | CROSS_OBSTACLES -> SAFE_HOLD（Obstacle input invalid）-> ABORT |
| invalid：passage | 通过 | GATE_ALIGN -> SAFE_HOLD（gate/1 不可见）-> ABORT |
| invalid：recognition | 通过 | 修复后 QR_INSPECT 只进入一次 SAFE_HOLD，持续无效后 ABORT；无恢复振荡，未进入 PAD_SEARCH |

以上记录不代表真实飞控或 Gazebo 动力学验收通过。非法识别首次测试曾发现 mock 在
SAFE_HOLD 改发空数组，导致 QR_INSPECT/SAFE_HOLD 振荡；修复后复测通过，状态机逻辑未改。

### 首门观测接近与稳定性

#13 对原包和新架次的逐帧诊断表明，柱区出口机位的地面视野距门墙前缘仍约 1.1 m，
门检测分数为 0 是因为尚未看到门，而不是检测器失效。主线 `841be69` 已包含视觉 PR
#49/#50/#51。首门观测接近实现只在视觉流有效但未跟踪时前往 `(8.05, 2.50, 2.20)`，
到位后仍要求新鲜 `gate/1 visible=true`，不放宽任何安全阈值。

该观测点高于避障默认 `max_z=1.8`，因此 bringup 通过既有参数设置 `avoidance_max_z=2.3`，
不修改避障源码或穿越高度。当前只完成纯逻辑回归，尚未验证实际航迹、障碍间隙、
门 1 持续可见性或完整主线，不能记为通过。

`17d590a` 的 VM 实飞已到达首门观测区并触发观测 goal，但首次可见时高度约 2.02 m，
距观测点 2.20 m 尚差 0.18 m，超过 0.15 m 高度容差。状态机提前发布精确对齐目标，
随后出现 visible=false 和 7 次恢复/失锁抖动，最终 ABORT；未进入门穿越、第二道门、
QR/PAD 或任务 DONE。该轮 `live_gazebo`、seed=42 的日志为
`~/airhust_data/integration/seed42_gate1_observation.log`，SHA-256 为
`65f55cf6019f61d0be21a90b2d151ff8cd83ea956a6005a669f462f5da901350`。

本次稳定性修复因此加入完整 XYZ 到位判断和首门连续 3 个不同时间戳可见确认，避免提前
对齐及恢复抖动。修复仍需在 VM 复验实际到位、连续可见、通过门 1 和后续主线，不得把上一轮
到达观测区写成通过。

### live_gazebo 联调记录

| 日期 | 提交 | seed | 输入 | 结果 | 首个阻断点 |
| --- | --- | ---: | --- | --- | --- |
| 2026-12-02 | `8e2d4f3` | 42 | `live_gazebo` | FAIL | PX4 尚未 ready 时 arming 连续失败 3 次，进入 ABORT；同时 `/livox/lidar` 无输入 |
| 2026-12-02 | `8e2d4f3` + `65fa403` | 42 | `live_gazebo` | PARTIAL | 起飞、悬停和柱区推进已通过；GATE_ALIGN 无 `gate/1` 跟踪目标，进入 SAFE_HOLD/ABORT |
| 2026-12-05 | `0c74c4b` | 42 | `live_gazebo` | FAIL | 29.602 s gate/1 失锁；34.650 s SAFE_HOLD 超时 ABORT，未进入 GATE_CROSS |
| 2026-12-05 | `d7ab4d4` | 42 | `live_gazebo` | PARTIAL | 42.052 s 首门越线并到达第二门观测区；gate/2 单帧可见后失锁，50.003 s ABORT |
| 2026-12-05 | `4e5bef1` | 42 | `live_gazebo` | PASS | 两道门完成，QR `doubao`，真实 `pad_doubao` 落点误差约 0.223 m，75.752 s DONE |

日志目录：`/home/airhust/.ros/log/68628af8-ee43-11f1-999b-9145f61c4a17/`。
该轮还触发了视觉依赖运行时 AutoUpdate；干净验收环境应先预装依赖并重启，不得依赖运行时安装。

bringup 已将 `fcu_action_timeout` 调到 12 秒、`service_max_failures` 调到 10，
仅用于覆盖 PX4 SITL 启动期。后续复测已通过解锁、起飞、悬停和柱区推进，
但这不等于完整主线通过。Livox 无输入属于独立阻塞，复测前必须确认真实 `/livox/lidar`
持续出帧。

后续 Livox 复测先使用仓库外 `~/livox_debug_models/livox_mid360` 覆盖，为 `laser_livox`
ray 传感器补充 `<always_on>true</always_on>`。实测 `/livox/lidar` 约 9.9 Hz，点云节点
持续输出障碍物数量，说明输入链路已恢复；相同 override 已收入
`src/airhust_complete_mission/models/livox_mid360`，由 `mission.launch` 优先加载。

该轮 seed 42 的首个主线阻断为视觉门检测：进入 GATE_ALIGN 后
`/vision/passage_targets` 持续为空，状态机报告 `Current passage gate/1 is not tracked`，
随后 SAFE_HOLD/ABORT。CameraInfo 和 MAVROS 位姿均存在，`passage_enabled=true`，需由视觉
方向结合实际 1.2 m 高度、图像与位姿时间差继续定位。不得用历史门位姿绕过该阻断。

本轮日志目录：`/home/airhust/.ros/log/246a68ae-ee46-11f1-999b-9145f61c4a17/`。
输入 bag：`~/airhust_data/integration/seed42_gate_inputs.bag`（约 29.3 MB，含图像、
CameraInfo、MAVROS 位姿、门目标和任务状态；不提交 Git）。

2026-12-05 的首门观测高度对照已完成上述第一个阻断：1.60 m 首门观测高度使 seed 42
在 42.052 s 完成第一门越线交接，并自动前往第二门观测区。第二门在 44.738 s
出现一帧 `visible=true`，44.938 s 变为 `visible=false`，没有取得连续 3 帧，因此
50.003 s ABORT。证据包：
[issue78-seed42-gate2-visibility-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/issue78-seed42-gate2-visibility-20261205.tar.gz)，
SHA-256 `6a6677cca5fd5220e37574d25b3bf78e3e6a431181299dbf7b0017234e75b7f5`。

`4e5bef1` 随后完成首个真实整机主线通过。状态序列为
`INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> GATE_ALIGN -> GATE_CROSS ->
GATE_ALIGN -> GATE_CROSS -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE`。
二维码连续三周期确认 `doubao`；最终 Gazebo 真值位置 `(5.278, -3.998, 0.059)`，
与真实 `pad_doubao` 中心 `(5.5, -4.0)` 水平误差约 0.223 m。柱区最近水平中心距离
0.4012 m，未发现进入柱体投影。原始 Livox 765 帧随通过包发布：
[seed42-full-pass-raw-livox-4e5bef1-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-full-pass-raw-livox-4e5bef1-20261205.tar.gz)，
SHA-256 `2b3eeed1e2c51b000cab01411360ce3192f18f75c3b3dda16753ad26cca74da2`。
该 `4e5bef1` 记录保留为历史架次。最终候选 `cdda418` 已另完成三 seed 通过，见
“三 seed 集成验收（3/3）”。

### 复现命令

先在仓库根目录执行 `catkin_make`，再确认 devel 中三个入口均已生成且可执行：

```bash
test -x ~/airhust-task5/devel/lib/mission_control/mission_node.py
test -x ~/airhust-task5/devel/lib/mission_control/mission_state_machine.py
test -x ~/airhust-task5/devel/lib/mission_control/mock_mission_input.py
```

每个场景都要重新启动 mock 和 mission_node，
避免上一轮的 DONE、ABORT、锁存状态或服务结果影响下一轮。roscore 可以持续运行。

终端 1：

```bash
roscore
```

终端 2（以 normal 为例；其他场景只替换 rosparam 的 scenario 值）：

```bash
source ~/airhust-task5/devel/setup.bash
rosparam set /mock_mission_input/scenario normal
rosrun mission_control mock_mission_input.py
```

终端 3：

```bash
source ~/airhust-task5/devel/setup.bash
rosrun mission_control mission_node.py
```

终端 4（逐条执行；echo 命令会持续占用终端）：

```bash
source ~/airhust-task5/devel/setup.bash
rostopic echo /mission/state
rostopic echo /mission/goal
rostopic hz /mission/state
rostopic info /mavros/setpoint_raw/local
```

预期 `/mission/state` 在变化时立即更新、稳定状态约 1 Hz；goal 的 frame 为 `map`，
四元数 `w=1`；`/mavros/setpoint_raw/local` 没有发布者（可能显示 unknown topic）。

| 场景 | 启动前参数 | 当前实现的预期状态序列 |
| --- | --- | --- |
| normal | `scenario=normal` | INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> GATE_ALIGN -> GATE_CROSS -> GATE_ALIGN -> GATE_CROSS -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE |
| empty | `scenario=empty` | INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> GATE_ALIGN -> SAFE_HOLD -> ABORT |
| stalled（识别流） | `scenario=stalled`，`stalled_input=recognitions` | 正常通过两道门到 QR_INSPECT -> SAFE_HOLD -> ABORT |
| stalled（位姿流） | `scenario=stalled`，`stalled_input=pose` | INIT -> TAKEOFF -> SAFE_HOLD -> ABORT |
| invalid（全部注入） | `scenario=invalid`，`invalid_input=all` | INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> SAFE_HOLD -> ABORT |

empty 的 recognition/passage 数组仍以 5 Hz 发布，因此不是“节点停止发布”。
当前状态机把持续空 passage 数组视为“当前门未被跟踪”，所以先 SAFE_HOLD，持续无目标再
ABORT；它不会进入 GATE_CROSS，也不会把空识别当成 QR/PAD 成功结果。

invalid 默认同时提供 `valid=false` 障碍、`visible=false` 门和非法识别标签，最先在
CROSS_OBSTACLES 被障碍输入拦截。要分别定位门和识别异常，使用以下独立参数：

```bash
# 门失锁：正常到 GATE_ALIGN，再 SAFE_HOLD -> ABORT，不得进入 GATE_CROSS
rosparam set /mock_mission_input/scenario invalid
rosparam set /mock_mission_input/invalid_input passage

# 识别非法：正常到 QR_INSPECT，再 SAFE_HOLD -> ABORT，不得进入 PAD_SEARCH/LAND
rosparam set /mock_mission_input/scenario invalid
rosparam set /mock_mission_input/invalid_input recognition

# 仅障碍无效：在 CROSS_OBSTACLES 进入 SAFE_HOLD -> ABORT
rosparam set /mock_mission_input/scenario invalid
rosparam set /mock_mission_input/invalid_input obstacles
```

`normal` mock 根据公开的 `/mission/state` 和 `/mission/goal` 推进位姿，每个 20 Hz 周期最多
移动 0.05 m，避免把目标切换误做成瞬时位置跳变；QR/PAD 阶段按图像周期发布识别结果。
setpoint feedback 为 20 Hz，位姿/FCU 状态为 20 Hz，
障碍为 10 Hz，识别与门环为 5 Hz。mock 不连接 Gazebo，不读取任何任务真值。

## 三 seed 集成验收（3/3）

在标准 Linux VM 构建后逐个执行。每个 seed 使用新的进程和独立日志；看到 `DONE` 或终止后，
先按 `Ctrl-C` 关闭当前 Gazebo/PX4，再启动下一个 seed，不能并行运行：

```bash
mkdir -p ~/airhust_data/integration
roslaunch mission_control bringup.launch seed:=42 gui:=false \
  2>&1 | tee ~/airhust_data/integration/seed42.log
# 确认本次进程完全退出后：
roslaunch mission_control bringup.launch seed:=7 gui:=false \
  2>&1 | tee ~/airhust_data/integration/seed7.log
# 确认本次进程完全退出后：
roslaunch mission_control bringup.launch seed:=2026 gui:=false \
  2>&1 | tee ~/airhust_data/integration/seed2026.log
```

```bash
grep -E 'LAYOUT seed=| -> |SAFE_HOLD|MISSION ABORT' \
  ~/airhust_data/integration/seed42.log
readlink -f ~/.ros/log/latest
```

| seed | LAYOUT / QR | 状态迁移日志 | 任务完成 | 落点与几何复核 |
| --- | --- | --- | --- | --- |
| 42 | 见下方原文；`doubao` | `INIT` 至 `DONE` 完整通过 | PASS，67.751 s ROS | 落点误差 0.145 m；柱体净空 0.597 m；门墙碰撞采样 0 |
| 7 | 见下方原文；`qianwen` | `INIT` 至 `DONE` 完整通过 | PASS，90.202 s ROS | 落点误差 0.221 m；柱体净空 0.703 m；门墙碰撞采样 0 |
| 2026 | 见下方原文；`pangu` | `INIT` 至 `DONE` 完整通过 | PASS，75.701 s ROS | 落点误差 0.117 m；柱体净空 0.677 m；门墙碰撞采样 0 |

完整验收要求每次从 INIT 到 DONE，并记录实际 LAYOUT、全部状态迁移、碰撞/中止原因和
异常注入结果。最终候选 `cdda418` 的证据目录：

- seed 42：VM `~/airhust_data/eval/cert-seed42-20261205-063957/`
- seed 7：VM `~/airhust_data/eval/cert-seed7-20261205-064312/`
- seed 2026：VM `~/airhust_data/eval/cert-seed2026-20261205-064726/`

每目录包含 `roslaunch.log`、`telemetry.bag`、`rosbag-info.txt` 和
`state-summary.txt`。三轮状态序列均为
`INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES -> GATE_ALIGN -> GATE_CROSS ->
GATE_ALIGN -> GATE_CROSS -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE`。
落点、柱体净空和门墙碰撞采样来自录包中的 `/gazebo/model_states` 离线几何复核，
只用于评测断言，不进入生产控制。

本轮不是无异常的理想日志：seed 42 发生过一次短暂 FCU state timeout 并恢复；三 seed
均覆盖真实视觉失锁/恢复和 `GATE_ALIGN -> GATE_CROSS` 提交路径。最终均到达 `DONE`。

最终 LAYOUT 关键内容（为便于表格阅读压缩空白；数值未改）：

```text
seed=42 pillars=[(-4.3596,-2.8394),(-8.4112,-3.5138),(-7.2215,-2.8848),(-3.8042,-4.6998),(-8.1659,-1.3992),(-7.3966,-3.8806),(-5.6855,-2.0171),(-5.2287,-5.0723)] doors=[(-0.8886689318343196,2),(2.0,1)] ring=(-0.39,-5.08) qr=doubao pads={'qianwen':-2.0,'doubao':-4.0,'pangu':-6.0}
seed=7 pillars=[(-7.0501,-1.3087),(-4.3712,-1.7868),(-4.0104,-3.6103),(-8.4127,-4.9867),(-6.0735,-3.4496),(-5.1996,-4.8885),(-6.9281,-4.9296),(-7.1617,-3.3002)] doors=[(-0.052134639390936766,1),(2.0,0)] ring=(-0.82,-4.44) qr=qianwen pads={'qianwen':-2.0,'doubao':-4.0,'pangu':-6.0}
seed=2026 pillars=[(-3.9895,-2.7579),(-4.6461,-4.9216),(-8.2633,-1.7733),(-7.3467,-3.6621),(-5.7303,-1.2005),(-5.7742,-5.012),(-5.2858,-2.8421),(-6.4505,-3.1978)] doors=[(-0.6805155016294439,2),(2.0,0)] ring=(1.21,-3.87) qr=pangu pads={'doubao':-2.0,'qianwen':-4.0,'pangu':-6.0}
```

## 2026-12-05 首门观测点按布局动态计算（方案 A，#11 03:46 结论）

依据视觉组 seed 7（首门 0/27 检出，观测点距门面 1.40 m）与 seed 42（门在 y=1.5，
固定观测 y=2.5 横向错开 1 m）的取证，首门观测点改为按布局动态计算：
`mission_spawner` 生成门布局后原子发布 `/mission_layout/gate1`（map 系，
world→map 转换在 `airhust_complete_mission` 内完成；其后补充 run ID 版本绑定），
`mission_control` 新增 `gate1_observe_offset_x=0.56`，读到布局参数后观测点取
`(gate1_x - 0.56, gate1_y, 1.60)`，读不到时回落固定值 `(8.05, 2.50, 1.60)`。
布局模式下门道搜索
从实际门道出发，仍只访问任务书三条合法门道（1.50/2.50/3.50 m）；不读取 Gazebo
真值，不改视觉接口，0.5 s 时效检查与 3 帧新鲜可见确认保留。

输入 = mock 单测数据，seed 不适用。本地 `python3
src/mission_control/test/test_state_machine.py` 共 51/51 通过（新增 4 项：布局覆写
观测点、合法门道搜索顺序、经 update 端到端下发生效、无效布局输入回落并保持门 2
不变）；`python3 src/airhust_complete_mission/test/test_spawn_seed.py` 2/2 通过；
py_compile、launch XML、`git diff --check` 通过。转换公式与 validation.md 记录的
三 seed LAYOUT 逐项核对一致（seed 42 → (8.6113, 1.50)、seed 7 → (9.4479, 2.50)、
seed 2026 → (8.8195, 1.50)）。

**未执行** `catkin_make`、ROS mock 与 seed 42/7/2026 整机复飞（本地无 ROS/Gazebo），
以 CI 与 VM 实飞为准。布局模式下 seed 42 观测点由 (8.05, 2.50) 变为约 (8.05, 1.50)，
已验证的 DONE 轨迹将改变，必须重跑三 seed 回归后才能更新本表。

### 2026-12-05 补充：按 #11 视觉侧复核条件修正（原子参数 + 计数清空）

针对 #11 视觉侧复核（2026-12-05 01:35）的条件 2/4/5 修正上一节实现：

- **原子参数**：`mission_spawner` 改为一次性写入 `/mission_layout/gate1`（单参数 dict
  `{"frame_id":"map","x":…,"y":…,"run_id":…}`），消除分写两参数的"新 x + 旧 y"
  读取窗口；启动时先删除上一轮参数，dict 用本轮 roslaunch `/run_id` 绑定版本；
  旧 run ID 或 `/run_id` 暂不可用时继续轮询，当前轮 payload 非法时才锁定完整 fallback；
  `mission_control` 读单参数并用纯函数 `layout_gate1_from_param` 校验
  （frame=`map`、有限、x∈[5,15]、y 为 1.5/2.5/3.5 门道 ±0.1），非法整体拒绝并记
  warn 日志，回落完整固定观测点，不与默认值混用。采纳后不再重读，无飞行中热更新。
- **可见周期计数清空**：`set_layout_gate1` 采纳布局时、以及六个搜索航点间切换时，
  显式清空 `passage_visible_key/count/stamp`，旧观测点的可见帧不得拼接进新点确认。

输入 = mock 单测数据，seed 不适用。本地 `python3
src/mission_control/test/test_state_machine.py` 共 55/55 通过（新增 4 项：原子参数
校验含负例、旧 run 先到后本轮合法值仍可采纳、采纳布局清空计数/搜索索引且非法输入不清、
搜索航点切换清空计数）；
`test_spawn_seed.py` 4/4 通过（单参数原子 payload、run ID 绑定、空 master/旧值清理）；
评测契约 6/6、Python 3.8 AST、py_compile、launch XML、`git diff --check` 通过。
**未执行** `catkin_make`、ROS mock 与 seed 42/7/2026 整机复飞（本地无 ROS/Gazebo），
以 CI 与 VM 实飞为准。

### 2026-12-05 补充：SAFE_HOLD 恢复去抖（防视觉时断时续振荡）

针对 #11 避障侧 seed 2026 门 2 失锁诊断（2026-12-05 03:36）的集成侧待办：
门 2 段 GATE_CROSS↔SAFE_HOLD 振荡 4 个循环，每次重入 SAFE_HOLD 都以当前已漂位姿
重新锚定，跨周期锚点累计走锚（setpoint 相对门 2 穿越起点真值 x+0.57/y+0.37 m），
且入场动量过冲重复叠加。根因恢复条件是单帧级的：`_recovery_blockers` 在任一
update 周期全部清零就立刻切回原状态，一帧有效视觉即退出 hold。

改动：新增 `safe_hold_recovery_dwell`（代码默认 0.0 = 旧行为；bringup.launch
默认 2.0 s）。SAFE_HOLD 中所有恢复输入（FCU/位姿/setpoint/视觉流等
`_recovery_blockers` 全集）须连续保持清晰达到该时长才允许恢复或确认越门；
期间任一 blocker 重现即重置计时。恢复窗语义不变：去抖消耗在
`safe_hold_abort_timeout`（15 s）窗口内，持续失锁仍按原超时 ABORT，止损能力
不受影响；越门确认路径同样受去抖约束（至多延迟 dwell，锚定悬停无风险）。

输入 = mock 单测数据，seed 不适用。本地 `python3
src/mission_control/test/test_state_machine.py` 共 59/59 通过（新增 4 项：
2.0 s 去抖内不恢复且失锁重置计时、0.0 s 保留单帧恢复旧行为、越门确认受去抖
约束、dwell 校验允许 0 拒绝负值）；评测契约 6/6、test_spawn_seed 4/4、
py_compile、launch XML、`git diff --check` 通过。
**未执行** `catkin_make`、ROS mock 与 seed 42/7/2026 整机复飞（本地无
ROS/Gazebo），以 CI 与 VM 实飞为准。注意：去抖改变门 2 失锁场景的恢复时序，
三 seed 复跑前应先在 VM 验证 seed 2026 的振荡是否被抑制（预期振荡循环数
显著减少；若视觉持续不可用仍应 15 s ABORT）。

### 2026-12-05 补充：越窗后重新对齐，避免 SAFE_HOLD 死锁

10-seed 扩展首轮（`main@7b10a50`）中，seed 6 在首门 `GATE_CROSS` 因横向/高度
越窗进入 `SAFE_HOLD` 后，安全保持目标来自当前位置；恢复条件又要求回到原锁存
穿越窗口，因此窗外保持无法自行恢复，15 s 后 ABORT。其他 seed 也有越窗后靠惯性
短暂回到窗口才恢复的情况，说明该失败受动力学非确定性影响。

修正：`GATE_CROSS`/`RING_CROSS` 一旦检测横向或高度越窗，立即放弃旧穿越锁存，
清除可见周期与搜索索引，在当前安全位置进入 `SAFE_HOLD`，并把恢复目标改为当前门的
`GATE_ALIGN`/`RING_ALIGN`。恢复必须取得新鲜当前门/环目标；首门仍要求 3 个不同
时间戳，之后重新完成 XYZ 对齐和锁存才可再次穿越。持续无目标或输入不可用仍在
15 s 后 ABORT，不通过扩宽横向窗口或“窗外续走”降低安全标准；目标、状态和 topic
接口均未变化。

输入 = mock 单测数据，seed 不适用。`test_state_machine.py` 60/60 通过（新增门 2
越窗回对齐用例，并扩展门 1 越窗恢复、普通 SAFE_HOLD 恢复和 gate-cleared 去抖回归）；
`test_evaluation_contract.py` 6/6、Python 3.8 AST、py_compile、`git diff --check`
通过。

VM 同一提交已完成 `catkin_make`，`mission_control` 66/66 测试通过。整机串行结果：

- seed 6：90.15 s DONE，无 SAFE_HOLD/ABORT，动态 gate/1=(9.322, 2.500)。
- seed 42：64.70 s DONE，动态 gate/1=(8.611, 1.500)。
- seed 7：105.15 s DONE，动态 gate/1=(9.448, 2.500)。gate/2 在 70.70 s
  越窗进入 SAFE_HOLD，70.702 s 记录将重对齐 gate/2，79.55 s 回 GATE_ALIGN，
  83.90 s 重新进入 GATE_CROSS，91.50 s 越门。
- seed 2026：109.90 s DONE，动态 gate/1=(8.819, 1.500)。两门分别在
  38.05 s、66.65 s 越窗，均按“重对齐 gate/1 / gate/2”路径恢复，再完成穿越；
  106.85 s 进入 LAND，109.90 s DONE。

三 seed 录包保存在 VM `~/airhust_data/gate-cross-realign/seed{42,7,2026}-three-*`。
CI 通过后方可合入；合入后还需在最终 main 上重跑 10-seed 扩展。

### 2026-12-05 补充：稳定途中观测提示合法门道

seed 2 在最终 main 复跑时未到 map jump：首门六点搜索在 82.05 s 耗尽后 ABORT。
实际 passage 中 gate/1 在 46.95–48.15 s 连续 7 个不同图像 stamp 稳定可见，
中心 `(8.64, 2.50)`；当时飞机位于 `(8.16–8.28, 1.92–1.99)`，未到达搜索点 2
`(8.032, 1.50)`，所以旧逻辑按“未完整 XYZ 到位不得锁定”持续返回；6 s 后推进
搜索点并清空计数，错过已经可见的门。

修复在不放宽 XYZ 到位和 3 帧新鲜可见规则的前提下，增加一次门道提示：仅当已在当前
门取得连续 `visible_cycles` 个新鲜可见周期、且尚未到达当前搜索点时，将下一次观测
目标 y 改到视觉门中心命中的合法任务书门道，并重置观测计时、搜索可见计数。飞机仍须
完整 XYZ 到达该观测点，并重新取得连续 3 个不同图像 stamp，才可锁存门中心、进入
对齐和穿越。提示只在该 passage index 内有效；搜索推进、布局更新、越窗重对齐或门
锁存时清除，不把视觉目标直接当作穿越中心，也不绕过错误侧/新鲜度检查。

输入 = mock 单测数据，seed 不适用。`test_state_machine.py` 61/61 通过（新增稳定
途中可见提示后重定向、计数清零、完整 XYZ 到点和重新锁存用例）；评测契约 6/6、
Python 3.8 AST、py_compile、`git diff --check` 通过。

### 2026-12-05 补充：越窗保持后允许空 passage 流回到搜索

在上述修复的最终 main `2f96ef7` 上复跑 seed 2，首门 GATE_CROSS 在 59.80 s
越窗进入 SAFE_HOLD，并正确记录将重对齐 gate/1；但安全位置已经看不到门，旧恢复
blocker 仍要求“新鲜可见目标”，因此 15 s 后 ABORT。该次失败排除了原始 map jump
错误，暴露的是恢复门槛仍过严。

修正：仅对“穿门越窗而进入 SAFE_HOLD”的恢复路径，要求 passage 数组仍新鲜且 valid；
数组可为空。满足后直接回 `GATE_ALIGN`，由正常观测点与六点几何搜索重新找门。
普通 SAFE_HOLD 恢复仍要求新鲜可见目标；passage 流超时/无效仍阻塞，15 s 后 ABORT。
该差异由一次性 `realign_after_cross` 标记承载，离开 SAFE_HOLD 时清除，故不会放宽
其他阶段的安全语义。

输入 = mock 单测数据，seed 不适用。两项修复叠加后状态机 61/61、评测契约 6/6、
Python 3.8 AST、py_compile、`git diff --check` 通过。

VM 联合修复已完成 `catkin_make`，`mission_control` 67/67 测试通过。seed 2
原始相机整机复飞为 **PASS**：动态 gate/1=(8.592, 2.500)，57.80 s 进入
GATE_CROSS，73.75 s 进入 QR_INSPECT，92.85 s DONE，无 SAFE_HOLD/ABORT。
录包 91.5 MB，SHA-256
`f490edf57d092fa464c1b039045afab7d7852f5619e670308f76a21656b3c5bf`。

随后同步已合入的视觉第二门修复（main `27b776b`），在最终候选 `b8afaae`
串行回归核心三 seed：

- seed 42：69.60 s DONE；首门 hint 在 30.85 s 实际触发；
- seed 7：73.50 s DONE；
- seed 2026：75.45 s DONE；首门 hint 在 32.00 s 实际触发；视觉 #113 生效后
  两门无 SAFE_HOLD。

最终最小遥测位于 VM `~/airhust_data/final-10seed-b8afaae/seed{42,7,2026}-*`。
`b8afaae` CI 通过。视觉组对 seed 42/7/2026/2 的发布链审计均无序号、重复 stamp
或发布缺口；seed 2 原图包与审计已上传 Release。10-seed 扩展未在最终首门修复后
全量重跑，#12 的 10-seed 要求仍单独开放，不以 3-seed PASS 扩大统计结论。
