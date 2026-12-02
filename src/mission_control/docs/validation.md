# mission_control 验证记录

## 自动测试

2026-12-01，在当前工作树使用 Python 3.8.16 执行：

```bash
python3 src/mission_control/test/test_state_machine.py
```

结果：24 项通过。覆盖正常穿门主线、空识别、重复时间戳、识别/门环/点云输入停止、
无效识别和位姿、QR 连续三周期、PAD 类别匹配、LAND 前复核、门/环失锁、
SAFE_HOLD 恢复、FCU 断连、map 跳变、服务连续失败、16 状态集合及生产节点发布边界。
新增静态检查覆盖 mock 节点名、6 个输入 topic、3 个 MAVROS 服务、4 个场景、
PassageTarget 常量、禁用接口和三个脚本的 catkin 安装清单。

当前 Windows 环境没有 ROS/Gazebo，未执行 `catkin_make`、rostest 或完整仿真。
下述 ROS mock 场景同样**未执行**，这里只提供可复现命令和当前代码的预期结果。
下表是待执行的 VM 验收记录，不是已通过结论。

## ROS mock 四场景（待测）

先在仓库根目录执行 `catkin_make`，再确认 devel 中三个入口均已生成且可执行：

```bash
test -x ~/airhust_ws/devel/lib/mission_control/mission_node.py
test -x ~/airhust_ws/devel/lib/mission_control/mission_state_machine.py
test -x ~/airhust_ws/devel/lib/mission_control/mock_mission_input.py
```

每个场景都要重新启动 mock 和 mission_node，
避免上一轮的 DONE、ABORT、锁存状态或服务结果影响下一轮。roscore 可以持续运行。

终端 1：

```bash
roscore
```

终端 2（以 normal 为例；其他场景只替换 rosparam 的 scenario 值）：

```bash
source ~/airhust_ws/devel/setup.bash
rosparam set /mock_mission_input/scenario normal
rosrun mission_control mock_mission_input.py
```

终端 3：

```bash
source ~/airhust_ws/devel/setup.bash
rosrun mission_control mission_node.py
```

终端 4（逐条执行；echo 命令会持续占用终端）：

```bash
source ~/airhust_ws/devel/setup.bash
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

## 三 seed 集成验收（待测）

在标准 Linux VM 构建后依次执行，每个 seed 使用单独终端和独立日志：

```bash
roslaunch mission_control bringup.launch seed:=42 gui:=false 2>&1 | tee /tmp/mission_seed42.log
roslaunch mission_control bringup.launch seed:=7 gui:=false 2>&1 | tee /tmp/mission_seed7.log
roslaunch mission_control bringup.launch seed:=2026 gui:=false 2>&1 | tee /tmp/mission_seed2026.log
```

```bash
grep -E 'LAYOUT seed=| -> |SAFE_HOLD|MISSION ABORT' /tmp/mission_seed42.log
```

| seed | LAYOUT 原文 | 状态迁移日志 | 任务完成 | 异常注入结果 |
| --- | --- | --- | --- | --- |
| 42 | 待测 | 待测 | 待测 | 待测 |
| 7 | 待测 | 待测 | 待测 | 待测 |
| 2026 | 待测 | 待测 | 待测 | 待测 |

完整验收要求每次从 INIT 到 DONE，并记录实际 LAYOUT、全部状态迁移、碰撞/中止原因和
异常注入结果。当前点云与避障节点尚未接入，因此在补齐前不应把任何 seed 标为完成。
