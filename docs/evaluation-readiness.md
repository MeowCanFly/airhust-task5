# 第五关提交评测就绪度审查

> 审查对象：第五关提交评测分支。初查基线为 `cb197bd`。
>
> 实现与三 seed 验证快照为 `cdda418`；squash 合入后以 `main` 最新提交作为最终交付。
>
> 审查日期：2026-12-05。
>
> 证据原则：当前 HEAD 的实测与旧提交的历史记录分开写；单测、CI、VM 构建、真实 SITL 闭环分开写；seed 42 单次结果不扩大为多 seed 结果。

## 1. 结论

当前仓库已完成四方向集成、Noetic 构建/全量测试和三 seed 真实 Gazebo 闭环。
最终候选 `cdda418` 的 seed 42、7、2026 均从 `INIT` 到 `DONE`，五项基础任务和随机性
目标均具备当前提交证据，可以进入提交评测状态。

可确认的正面结论：

- `cdda418` 在隔离的 Noetic VM worktree 完成 `catkin_make`。
- VM 完整测试为 `258 tests, 0 errors, 0 failures, 0 skipped`，包含真实 PAD ONNX、QR、门检测、点云 ROS 链路、seed 选择与避障回归。
- 本地 Windows 纯 Python 回归共 `222` 项通过：任务状态机 47、启动契约 6、随机 seed 2、避障 APF 44、避障节点 66、避障自检 26、布局回归 1、视觉纯测试 30。
- 三 seed 均完成两道门和正确图片降落：42/7/2026 对应 QR 为 `doubao/qianwen/pangu`。
- Gazebo 真值离线复核的落点误差为 0.145/0.221/0.117 m；柱体最小净空为 0.597/0.703/0.677 m；门墙碰撞采样均为 0。

主要阻断：

- 当前证据是三 seed 3/3，不是大样本统计；扩展 seed 仍能提高置信度，但不阻断本次提交。
- 碰撞结论使用 `/gazebo/model_states` 的离线几何复核，不是 Gazebo contact sensor 的独立计数；正式扣分仍以评测方碰撞判定为准。
- 双项加分链路未实现：`return_corridor_enabled=true` 会被拒绝，`RETURN_CORRIDOR` 只保留状态名。当前只能争取穿门或穿环中的一项，不能取得两项都完成的额外 60 分。
- 干净克隆仍依赖仓库外标准环境：PX4 `px4`/`simulation` 包、Livox ROS1 消息 underlay、`libzbar0`、Ultralytics/ONNX Runtime 不在仓库内完整提供。CI 的 Livox 包只是消息编译桩。

**就绪判定：基础主线达到可提交评测状态。三 seed 3/3；门环双项加分明确未实现。**

### 候选分支新增修复

| 问题 | 候选实现 | 当前证据 |
| --- | --- | --- |
| 无参启动每次布局相同 | 默认 `seed=-1`，系统随机源生成并记录实际 seed；显式 seed 不变 | seed 选择单测、launch 契约测试 |
| 随机门不在固定观测门道 | 两个高度 × 三条门道共六个安全航点；稳定观测后锁存中心，再完成有界穿越 | 三 seed 均完成门区，seed 7/2026 使用增强搜索 |
| Livox 近柱顶连续盲区 | 在柱区入口先爬升到 2.0 m，再完成 `x=6.5` 穿越；保留 APF 和障碍输入有效性检查 | 三 seed 柱体最小净空均 >0.59 m |
| PAD 区外同名误检 | `PAD_APPROACH` 与最终 `LAND` 复核都执行候选区校验 | 新增误落回归 |
| bringup 依赖和入口不完整 | 声明四方向与 MAVROS 运行依赖；静态检查完整节点接入和模型资产 | 启动契约 6 项 |

## 2. 状态标记

| 标记 | 含义 |
| --- | --- |
| 实证通过 | 有真实 ROS/SITL 运行记录，输入、提交和结果足以支持该结论。多 seed 结论要求每一轮都有独立闭环记录。 |
| 实证部分通过 | 当前提交或历史提交真实运行过，但只覆盖部分得分点、部分 seed 或缺少完整判定字段。 |
| 仅单测 | 只通过纯逻辑、ROS stub、mock 或 CI 测试，不能证明飞行动力学、传感器和飞控链路。 |
| 仍待 VM | 仓库内没有当前提交可核对的完整运行证据，或本轮未完成。 |

## 3. 任务书五个得分点逐条映射

任务书正文写“四个得分点、满分 180”，但评分表列了五行，分值相加为 `30 + 50 + 60 + 10 + 40 = 190`。提交和答辩时不能自行猜测哪一种口径，建议提前向评测方确认。下表按五个可见得分行审查。

| 任务书得分点 | 当前实现 | 自动测试覆盖 | 已记录 / 本轮证据 | 就绪状态 |
| --- | --- | --- | --- | --- |
| 起飞并稳定悬停至 1.2 m、保持 3 s（30） | `INIT -> TAKEOFF -> HOVER_3S`，检查 FCU、map 位姿、setpoint 连续性和位置容差 | 状态机单测、full-stack VM 测试 | 三 seed 均进入并离开 `HOVER_3S` | 实证通过 |
| 从 `x < 1` 穿到 `x > 7` 的避障区，每碰撞扣 10（50） | 点云 `ObstacleArray`、APF、近距限速、2.0 m 柱区巡航 | 点云 gtest/rostest、避障 137 项、布局 500/500 | 三 seed 均越过 `x=6.5`；真值几何净空 >0.59 m，碰撞采样 0 | 实证通过；正式分值以评测方碰撞判定为准 |
| 完成穿门或穿环（60），两项都完成另计 60 | 默认两道 `GATE_ALIGN -> GATE_CROSS`；稳定观测提交 + 有界穿越 | 状态机 47 项、视觉门环回放、避障通过轴航向 | 三 seed 均完成两门；门墙碰撞采样 0 | 实证通过；双项加分未实现 |
| 在二维码上方解码，得 10 | QR 三分类；同一标签连续 3 个不同图像周期 | QR 单测/ROS rostest、状态机连续性 | seed 42/7/2026 识别 `doubao/qianwen/pangu` | 三类随机内容实证通过 |
| 到对应图片上方并正确降落，得 40；降错 0 | PAD 三候选、类别/候选区/时效复核、LAND 前复核 | ONNX 三类 ROS 测试、状态机安全回归 | 三轮落点误差 0.145/0.221/0.117 m | 实证通过 |

### 3.1 分数判断边界

- 进入 `GATE_ALIGN`、采到二维码或调用降落服务都不自动等于得分。
- 避障分必须结合真实碰撞，门/环分必须真实完成通过动作，图片分必须匹配二维码类别且最终落点正确。
- 最终候选已有三 seed 完整闭环；后续扩展 seed 应继续追加，不回写本轮结果。

## 4. upstream README 随机性要求逐条映射

upstream README 要求柱子、门的位置和门型、环的位置、二维码内容、图片摆放顺序在每次启动变化。

| 随机项 | 生成实现 | 可复现机制 | 已核实问题 |
| --- | --- | --- | --- |
| 柱子位置 | `spawn_random.py` 从 `pillar_layouts.json` 的 100 个预设布局随机选一组；8 根柱、半径 0.1 m、高 1.5 m | 默认 `seed=-1` 时由 `SystemRandom` 选择并记录实际正整数 seed；显式 seed 固定序列；日志有 `LAYOUT seed=...` | 预设布局不是每次现场连续采样，但符合随机布局范围；seed 选择和 launch 契约已有自动测试 |
| 两道门位置和门型 | 一道固定 map `x=11.5`，另一道在 map `x=8.5..9.5`；从左/中/右三种通道中随机取两种且不重复 | 使用同一 Python 随机序列 | seed 42/7/2026 的 LAYOUT 已写入 `validation.md`，三道布局不同 |
| 方环位置 | map `x=8.5..11.0`、`y=-1.3..0.3` 连续随机 | 同上 | 当前默认主线是门，方环随机位置没有完整闭环验证 |
| 二维码内容 | `doubao/qianwen/pangu` 随机选一个 | 同上 | 三 seed 分别命中三类内容并匹配对应图片 |
| 三张图片顺序 | 三个类别 `random.shuffle` 后依次放到 `y=-2/-4/-6` | 同上 | 三 seed 图片映射不同，降落类别均正确 |

必须明确：

- 同 seed 的预期是可复现，不等于不同 seed 已通过。
- 候选分支的 `mission.launch` 和 `bringup.launch` 默认 seed 为 `-1`。无参启动从系统随机源选择并记录新 seed；
  显式 `seed:=42/7/2026` 仍用于可复现验收。
- 评测至少显式执行三个不同 seed；建议固定为 `42, 7, 2026`，并把完整 `LAYOUT` 行作为证据。

## 5. 当前证据台账

| 证据 | 提交 | 输入 | 结果 | 可用于什么结论 |
| --- | --- | --- | --- | --- |
| Noetic CI | `cb197bd` | 无 Gazebo/PX4 的 CI 容器 | 241 tests / 0 failures / 0 skipped | 构建和自动测试成立 |
| VM 干净归档构建与全量测试 | `cb197bd` | Git 跟踪文件干净归档 | 243 tests / 0 failures / 0 skipped | Noetic 构建、C++、ROS rostest、真实 ONNX/QR/PAD 测试成立 |
| 最终 VM 构建与全量测试 | `cdda418` | 隔离 git worktree，Noetic VM | 258 tests / 0 errors / 0 failures / 0 skipped | C++、ROS rostest、真实模型、seed 与避障回归成立 |
| 最终三 seed 整机 | `cdda418` | `live_gazebo`，三轮串行 | 42/7/2026 全部 `DONE`；落点误差 0.145/0.221/0.117 m | 基础五项任务与随机场景通过 |
| 初查 seed 42/7 抽查 | `cb197bd` | `live_gazebo` | 140 s 内停在 `GATE_ALIGN` | 保留为定位固定门道问题的历史失败证据 |
| 旧 seed 42 完整主线 | `4e5bef1` | `live_gazebo` | 两道门、QR `doubao`、`pad_doubao`、约 75.752 s `DONE` | 历史正例；不能替代当前 HEAD 复验 |
| 旧错误降落架次 | `f9eee83` | `live_gazebo` | 到 `DONE` 但落在二维码附近，不是正确图片 | 证明“到 DONE”仍可能视觉分失败；后续修复需复飞 |
| 点云移动 bag 回归 | 见点云 README | seed 42 bag | 召回约 67%，P95 中心误差约 0.20 m，重复实例 0 | 算法离线/回放部分成立，不是三 seed 碰撞验收 |
| 避障离线回归 | 当前 HEAD | 生成布局与模拟路线 | 500/500 路线可达 | 算法与布局兼容性成立，不等于真机无碰撞 |

## 6. 评测人员的最短操作手册（从干净克隆开始）

### 6.1 前置条件

- Ubuntu 20.04、ROS Noetic。
- 标准 VM 中应已有 `/home/airhust/PX4-Autopilot` 和 Livox ROS1 underlay。
- 首次准备视觉依赖：

```bash
sudo apt-get update
sudo apt-get install -y libzbar0
python3 -m pip install --user -r src/perception_vision/requirements.txt
python3 -m pip install --user -r src/perception_vision/requirements-yolo.txt
```

若评测机离线，必须提前缓存 wheel；若 Ultralytics 尝试在线自动更新，先完成依赖安装并禁用运行时更新。

### 6.2 克隆、构建和预检

```bash
git clone <仓库地址> airhust-task5
cd airhust-task5
# 默认 main 即最终 squash 交付提交；cdda418 是上述 VM/三 seed 的实现验证快照。

source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash --extend
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt

catkin_make -j2
source devel/setup.bash --extend

# 必须在加载本工作区之后导出，否则 source devel/setup.bash 可能重建
# ROS_PACKAGE_PATH 并丢掉 PX4。
export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

rospack find px4
rospack find simulation
rospack find livox_ros_driver2
rosmsg show livox_ros_driver2/CustomMsg >/dev/null
python3 -c "import cv2, numpy, pyzbar, ultralytics, onnxruntime"
sha256sum src/perception_vision/models/pad-yolo26n.onnx
```

模型 SHA-256 应为：

```text
6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9
```

### 6.3 自动测试

```bash
catkin_make -j2 run_tests
catkin_test_results
```

最低接受标准：

- `258 tests, 0 errors, 0 failures, 0 skipped`；若某台机器环境不同，至少不得出现 error/failure/skip。
- `pointcloud_node_test`、真实 PAD rostest、QR rostest 和门检测 rostest 必须实际存在，而不是被依赖缺失自动跳过。

### 6.4 单 seed 验收命令

```bash
roslaunch mission_control bringup.launch \
  seed:=42 gui:=false interactive:=false \
  2>&1 | tee "$HOME/airhust_eval_seed42.log"
```

运行期间必须确认：

- `/usb_cam/image_raw` 与 `/usb_cam/camera_info` 持续更新。
- `/livox/lidar` 持续约 10 Hz。
- `/pointcloud/obstacles` 持续约 10 Hz，默认 `frame_id=map`。
- `/vision/passage_targets`、`/vision/recognitions` 持续约 5 Hz。
- `/mavros/setpoint_raw/local` 持续不低于 20 Hz。
- 日志出现 `LAYOUT seed=...`，状态机最终出现 `LAND -> DONE: Landing completed`。
- 同一架次记录真实碰撞、二维码期望值、匹配图片类别及最终落点。

### 6.5 三 seed 串行矩阵

必须一轮结束后再启动下一轮，禁止并行 Gazebo。建议每轮 240 秒硬超时：

```bash
for seed in 42 7 2026; do
  timeout --signal=INT --kill-after=15s 240s \
    roslaunch mission_control bringup.launch \
      seed:="$seed" gui:=false interactive:=false \
      2>&1 | tee "$HOME/airhust_eval_seed${seed}.log"
  sleep 10
done
```

| order | seed | 当前基线 | 本轮必须记录 | 放行条件 |
| ---: | ---: | --- | --- | --- |
| 1 | 42 | 最终候选 PASS：`doubao`，落点误差 0.145 m | LAYOUT、全状态序列、碰撞、QR、PAD、落点、日志 | 满足 |
| 2 | 7 | 最终候选 PASS：`qianwen`，落点误差 0.221 m | 同上 | 满足 |
| 3 | 2026 | 最终候选 PASS：`pangu`，落点误差 0.117 m | 同上 | 满足 |

三行现均有独立证据，状态为“三 seed 通过 3/3”。

### 6.6 验收日志筛选

```bash
grep -E 'LAYOUT seed=| -> |SAFE_HOLD:|MISSION ABORT' \
  "$HOME/airhust_eval_seed42.log"

grep -c 'GATE_ALIGN -> GATE_CROSS' "$HOME/airhust_eval_seed42.log"
grep -q 'LAND -> DONE: Landing completed' "$HOME/airhust_eval_seed42.log"
```

## 7. 异常注入矩阵

异常测试分两层：mock/ROS 层用于稳定验证状态机；live 层用于确认真实链路。mock publisher 不得与真实同 topic 发布者同时运行。

| 场景 | 注入方式 | 预期行为 | 当前证据 |
| --- | --- | --- | --- |
| 起飞前 PX4 未 ready | 在 SITL 启动早期观察 arming/offboard | 重试受上限约束，持续失败进入 `ABORT`，不得无限等待 | ROS mock 与代码测试有覆盖；真实启动参数已延长窗口 |
| 点云停发 | mock `stopped` 或 live 中断 `/livox/lidar` | 0.4 s 后输出 `valid=false`；任务在 `CROSS_OBSTACLES` 进入 `SAFE_HOLD` | 点云 ROS 测试、状态机测试通过 |
| 点云全部无效 | `mock_scenario:=invalid` | `valid=false`，不得把诱饵障碍当有效数据 | 测试通过 |
| 障碍有效空列表 | `mock_scenario:=empty` | `valid=true, obstacles=[]`，没有历史近邻时正常飞行 | 点云和避障测试通过 |
| 近距障碍或 10 Hz 单帧漏检 | 避障 `selfcheck.launch` / `test_avoidance_node.py` | 0.65–0.10 m 净距线性限速，0.10 m 内删除朝柱速度，记忆仅 `CROSS_OBSTACLES` | 仅单测/自检；真实近柱闭环不全 |
| 门环停发 | `/vision/passage_targets` 停发 | 0.6 s 超时进入 `SAFE_HOLD` | 状态机测试通过 |
| 门环 `visible=false` | mock passage invalid 或 live 失锁 | 禁止继续精确通过；实时失锁撤下目标 | 状态机测试通过；真实门环仍依赖复飞 |
| 二维码空数组 | 发布有效空识别数组 | 中断连续计数，状态机可等待，不误判成功 | 测试通过 |
| 识别流停止 | `stalled_input=recognitions` | `QR_INSPECT` 进入 `SAFE_HOLD`，持续失败 `ABORT` | ROS mock 记录通过 |
| 错类别图片 | 发布 `pad:qianwen` 而 QR 为 `doubao` | 不进入 `PAD_APPROACH` | 测试通过 |
| 正确标签但候选区外 | 错误 map 位置发布匹配标签 | 拒绝，不得误落 | 测试通过 |
| 位姿停发/非法 frame | 停发 `/mavros/local_position/pose` 或错误 frame | 0.5 s 进入 `SAFE_HOLD`；恢复需新数据 | 测试通过 |
| FCU 断连 / OFFBOARD 丢失 | mock 或 live 断连 | 安全保持；不可恢复进入 `ABORT` 并在条件允许时请求降落 | 测试与 ROS mock 通过 |
| `valid=false` 障碍内容非空 | 附带诱饵障碍 | 下游必须忽略内容并悬停 | 测试通过 |

## 8. 证据采集模板

每轮验收保存为独立目录，例如 `~/airhust_eval/seed42/`，至少包含：

```text
seed42/
  metadata.md
  roslaunch.log
  rosbag.bag
  topics.txt
  mission_states.txt
  gazebo_models.txt
  collision_check.txt
  vision_final.txt
  gate_landing.txt
  SHA256SUMS
```

`metadata.md` 使用以下字段：

```markdown
# Seed 验收记录

- Branch:
- Commit:
- Clean clone / worktree:
- ROS distro:
- PX4 commit/version:
- Gazebo version:
- Model SHA-256:
- Seed:
- LAYOUT exact line:
- Start/end ROS time:
- Result: PASS / PARTIAL / FAIL / TIMEOUT
- State sequence:
- Takeoff height and hover duration:
- Obstacle region entered/exited x:
- Collision count and evidence:
- Minimum pillar center/surface clearance:
- Gate or ring used:
- Gate IDs and crossing evidence:
- QR truth / detected label / consecutive distinct stamps:
- Expected pad / detected pad:
- Final Gazebo position:
- Matching pad center:
- Horizontal landing error:
- SAFE_HOLD/ABORT reasons:
- First failure:
- Logs and SHA-256:
```

建议录制：

```bash
rosbag record -O ~/airhust_eval/seed42/rosbag.bag \
  /usb_cam/image_raw /usb_cam/camera_info \
  /livox/lidar /livox/imu \
  /mavros/local_position/pose /mavros/state \
  /mavros/setpoint_raw/local /mavros/setpoint_raw/target_local \
  /pointcloud/obstacles /vision/recognitions /vision/passage_targets \
  /mission/goal /mission/state /gazebo/model_states
```

`/gazebo/model_states` 和布局日志只用于测试断言与离线评分，不能被生产控制节点订阅。

## 9. 常见失败诊断树

### 9.1 `Resource not found: px4`

1. 执行 `rospack find px4`。
2. 确认 `AIRHUST_PX4_DIR` 指向真实 PX4 目录。
3. 先 `source devel/setup.bash --extend`，再导出 `ROS_PACKAGE_PATH`；本审查实际遇到过加载 workspace 后 PX4 路径被覆盖。
4. 确认 `Tools/sitl_gazebo` 也在 `ROS_PACKAGE_PATH`。

### 9.2 Gazebo 启动但没有柱子、门、环或图片

1. 查找 `mission_spawner` 是否成功等待 `/gazebo/spawn_sdf_model`。
2. 检查日志是否有 `LAYOUT seed=...`。
3. 检查 `$GAZEBO_MODEL_PATH` 是否包含 `src/airhust_complete_mission/models`。
4. 不应设置 `randomize=false`。
5. 若 spawner 在 Gazebo 服务就绪前退出，整轮无效，必须重启。

### 9.3 `/livox/lidar` 无数据

1. `rostopic info /livox/lidar`，确认类型是 `livox_ros_driver2/CustomMsg`。
2. `rostopic hz /livox/lidar`，确认约 10 Hz。
3. 检查 `livox_mid360/model.sdf` 的 `always_on`、Gazebo 模型搜索路径和 PX4 `mid360.csv` 环境。
4. 检查实际 `header.frame_id` 是否与参数 `laser_livox` 一致。
5. 输入持续停发时预期 `valid=false`；持续 `valid=false` 不是传感器正常。

### 9.4 点云有输入但任务不前进

1. `rostopic echo -n1 /pointcloud/obstacles`，确认 frame 为 `map`。
2. 查看管线日志：`input -> finite -> range -> ROI -> voxel -> denoised -> clusters`。
3. 若近距柱体为 0，检查 `min_range`、近场单层部分弧逻辑和实际回波。
4. 若 ROI 后为 0，核对 `map` 原点、外参和位姿是否跳变。
5. `valid=false` 时不得继续穿越；先修复输入，不要放宽状态机安全阈值。

### 9.5 停在 `GATE_ALIGN`

1. `rostopic echo /vision/passage_targets`，确认当前 gate ID 有 `visible=true`。
2. 核对 `header.stamp` 与图像、位姿时间，超时 0.6 s 会进入 `SAFE_HOLD`。
3. 检查门 ID 是否按 map x 排序且稳定，不在相邻帧交换。
4. 检查观测点、冻结航向、扫描幅角和当前门型是否匹配。
5. 若为 `visible=false`，只能等待新观测，不能用历史位姿继续通过。

### 9.6 PX4 尚未 ready 就 `ABORT`

1. 查找 arming/offboard 服务失败次数。
2. 检查 `/mavros/state` 是否 connected、armed、OFFBOARD。
3. 检查 `/mavros/setpoint_raw/target_local` 是否连续至少 1 s。
4. 不要仅通过延长超时掩盖持续 EKF/home 初始化失败。

### 9.7 QR 不确认

1. 检查 `RecognitionResultArray.header` 和外层 stamp。
2. 同一标签必须来自 3 个不同图像时间戳。
3. 空结果会重置连续计数；重复 stamp 不增加计数。
4. 非 `doubao/qianwen/pangu` 的标签必须被拒绝。

### 9.8 到达 `DONE` 但降落错误

1. 以 Gazebo 真值核对最终 iris 位置，而不是只看状态机 `DONE`。
2. 检查最后若干帧 `pad:<类别>` 是否与 QR 类别一致。
3. 检查图片 map 中心是否落在三个候选点容差内。
4. 检查二维码自身是否同时被 PAD 模型误判为图片。
5. 检查 `LAND` 前最新识别是否未超时。
6. 清空前轮 DONE 锁存状态后重跑；不要在旧 ROS 图上继续同一架次。

### 9.9 每次启动布局都一样

候选分支默认不会复用固定 seed。若仍观察到相同布局，先检查实际 `LAYOUT seed=...` 与日志中的自动 seed；
三 seed 验收仍显式传 `42/7/2026`。不要把同 seed 的可复现性当作随机鲁棒性。

### 9.10 三个 seed 不能并行

标准 VM 实测 Livox 与 Gazebo 负载高。必须串行运行，启动下一轮前确认 `gzserver`、PX4 和上一轮 `roslaunch` 都已退出。

## 10. 提交前 checklist

- [x] 将实现与三 seed 验证固定到 `cdda418`；最终交付以 squash 后的 `main` HEAD 为准，
  提交前清理未跟踪证据和临时产物。
- [x] `git diff --check` 通过。
- [x] 当前 commit 在隔离 Noetic worktree 完成 `catkin_make`。
- [x] 当前 commit 的 `catkin_make run_tests && catkin_test_results` 为 258 tests、0 error/failure/skip。
- [x] 模型 SHA-256、来源、指标和大小与 `models/README.md` 一致。
- [x] 首选的 `pad-yolo26n.onnx` 已跟踪，其他权重、数据集、runs 未跟踪。
- [x] 评测依赖和安装命令已归档在 Markdown 文档。
- [x] `rospack find px4/simulation/livox_ros_driver2` 在 VM 验证成功。
- [x] 使用显式 `42 / 7 / 2026` 三轮串行运行，不并行 Gazebo。
- [x] 三轮均有 LAYOUT、遥测 bag 和完整唯一状态序列。
- [x] 三轮均从 `INIT` 到 `DONE`。
- [x] 每轮用 Gazebo 真值离线复核柱体和门墙几何，碰撞采样为 0。
- [x] 每轮二维码与 QR 真值一致，均取 3 个不同图像时间戳。
- [x] 每轮实际降落类别与图片顺序匹配，落点误差可复算。
- [x] 点云停发/无效、视觉停发/失锁、位姿超时、FCU 中断等异常由 mock/ROS 测试覆盖。
- [x] 演示命令只使用公开 topic/service，不使用测试真值控制。
- [x] 提交说明明确写出三 seed 3/3。
- [x] 明确双项加分未启用。
- [x] 仓库文档统一为“最终候选三 seed 3/3”。

## 11. 可能导致评测失败的仓库内风险

按阻断程度排序：

1. **P0：双项加分未实现。** `return_corridor_enabled=true` 会拒绝启动；基础主线不依赖该项。
2. **P1：碰撞统计不是独立 contact sensor。** 当前为 Gazebo 真值离线几何复核，正式扣分仍以评测方判定为准。
3. **P1：干净环境不是完全自包含。** PX4、Livox ROS1 underlay和视觉 Python 依赖依赖标准 VM；README 已给出安装命令，但仍需预装。
4. **P1：CI 不含 Gazebo/PX4/真实 Livox。** `.github/workflows/ci.yml` 只做构建、测试和 Livox 消息桩；整机证据来自 VM 实跑。
5. **P1：三 seed 不是大样本统计。** 当前完成内部 3-seed 阶段验收，但 `#12` 要求的
   至少 10-seed 扩展仍未完成；继续扩展不改变本轮 3/3 结果。
6. **P1：任务书分值口径不一致。** PDF 写四个得分点/180 分，表内五项合计 190；答辩按单项验收陈述。
7. **P2：`docs/interfaces.md` 的部分早期 VM 实测说明已滞后。** 应以更新后的包 README、`validation.md` 和最终三 seed 证据为准。
8. **P2：VTK 环境可能产生缺失组件警告。** 本 VM 构建成功，但换机仍可能需要补齐 VTK 开发包。

## 12. 快速放行建议

基础主线的放行步骤已经完成：

1. `cdda418` 完成 VM 构建和 258 项测试。
2. seed 42、7、2026 依次完成 `INIT -> DONE`。
3. 三轮 QR、落点、柱体净空和门墙几何复核写入 Markdown。
4. 后续若继续迭代，新增 commit 必须重新跑构建、测试和三 seed，不能沿用本记录。
