# 第五关提交评测就绪度

> 最终生产代码基线：`ef1e4fb`
>
> 最终整机候选：`b8afaae`
>
> 审查日期：2026-12-05
>
> 原则：当前结论、历史数字、单项测试、CI、回放、整机三 seed 和未完成专项必须分层书写。

## 1. 放行结论

**基础主线达到可提交评测状态。**

- 核心 seed 42、7、2026 三个不同动态布局均从 `INIT` 到 `DONE`；
- QR 分别为 `doubao`、`qianwen`、`pangu`；
- seed 2 原始相机架次 PASS，视觉发布链完成审计；
- 该生产代码基线 CI 通过；
- 动态首门、hint、越窗重对齐、恢复去抖和第二门错侧都有代码/整机证据。

不阻断提交、但必须公开的边界：

- 核心三 seed 不是 10-seed 大样本；
- 门 + 环双项未实现；
- 低空近柱原始 Livox 零回波仍可能发生；
- #47 的全部受控固定偏航/固定高度/注入失锁专项未穷尽；
- 最终文档收尾没有重新执行历史 258 项全工作区测试组合和全部 land/collision 真值复核。

## 2. 最终代码和整机证据的关系

| 对象 | SHA/编号 | 含义 |
| --- | --- | --- |
| 最终生产代码基线 | `ef1e4fb` | 提交评测生产代码 |
| 最终整机候选 | `b8afaae` | 42/7/2026 和 seed2 所用代码 |
| 最终代码 CI | run `47491585056` | `ef1e4fb` 自动化检查 |

`b8afaae..ef1e4fb` 的差异只有 `validation.md` 和视觉 `final-handoff.md` 两份文档，生产代码一致。

## 3. 当前验证矩阵

| 证据 | 结果 | 能证明 | 不能证明 |
| --- | --- | --- | --- |
| `ef1e4fb` CI | 通过 | 干净 CI 编译/自动测试 | PX4 飞行、相机、Livox 实时 |
| 集成状态机 | 61/61 | 状态、布局、hint、越窗、恢复、QR/PAD 等逻辑 | Gazebo 动力学 |
| 启动契约 | 6/6 | 完整真实链路只接一次、seed、依赖、模型、Livox 配置 | 飞行成功 |
| mission_control VM | 67/67 | 61+6 在 Noetic VM 包级通过 | 全工作区 258 或三 seed |
| seed 42/7/2026 | 3/3 DONE | 三条不同动态布局闭环 | 10-seed/所有布局 |
| seed2 原图 | PASS | 真实图像、视觉发布/time/状态消费闭环 | hint 分支端到端 |
| 历史 `cdda418` | 258 tests | 历史全工作区曾通过 | 最终提交同测试数 |

## 4. 最终三 seed

| seed | gate1 map | QR | DONE | 关键说明 |
| ---: | --- | --- | ---: | --- |
| 42 | `(8.611,1.500)` | `doubao` | 69.60 s | 30.85 s hint |
| 7 | `(9.448,2.500)` | `qianwen` | 73.50 s | 第二动态布局 |
| 2026 | `(8.819,1.500)` | `pangu` | 75.45 s | 32.00 s hint；#113 后两门错侧 0 |

seed2：

- gate1 `(8.592,2.500)`；
- `doubao`；
- 92.85 s DONE；
- gate/1 20 个唯一 visible stamp，最长连续 10，错侧 0；
- 56.600 s 正常锁存；
- hint 未触发，不能把该架次当 hint 分支验证。

## 5. 任务书得分点

| 得分项 | 实现 | 最终证据 | 状态 |
| --- | --- | --- | --- |
| 起飞、到 1.2 m、悬停 3 s | INIT/TAKEOFF/HOVER_3S | 三 seed 进入并离开 | 通过 |
| 穿过柱区 | 点云 valid、APF、硬安全层、2 m 航线 | 三 seed 进入门区 | 基础闭环通过 |
| 完成门/环 | 默认两门，稳定锁存+有界穿越 | 三 seed 完成两门 | 只对门模式 |
| 识别二维码 | 三类别，三不同图像周期 | doubao/qianwen/pangu | 通过 |
| 到对应图片降落 | 类别+候选区+LAND 前复核 | 三 seed DONE；seed2 视觉审计 | 基础闭环通过 |
| 门+环双项额外分 | `RETURN_CORRIDOR` 禁用 | 无 | 未实现 |

正式碰撞与落点仍以评测方规则为准。历史 CDDA418 的落点/净空是支撑证据，不是最终二轮真值重测。

## 6. 干净环境前置条件

标准 Ubuntu 20.04 / ROS Noetic VM 必须已有：

- PX4 SITL 和 Gazebo Classic；
- MAVROS；
- Livox ROS1 driver/消息 underlay；
- OpenCV、NumPy、pyzbar、libzbar；
- Ultralytics、ONNX Runtime；
- 可用 X11/图形会话使 Gazebo 相机产生图像。

仓库提交的模型：

```text
src/perception_vision/models/pad-yolo26n.onnx
SHA-256 6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9
```

CI 中的 Livox 包可能只是消息编译桩，不能替代标准 VM 实时传感器。

## 7. 最短构建与预检

```bash
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash

export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
catkin_make -j2
source devel/setup.bash --extend

rospack find px4
rospack find simulation
rospack find livox_ros_driver2
rosmsg show livox_ros_driver2/CustomMsg >/dev/null
python3 -c "import cv2, numpy, pyzbar, ultralytics, onnxruntime"
sha256sum src/perception_vision/models/pad-yolo26n.onnx
```

自动测试：

```bash
catkin_make -j2 run_tests
catkin_test_results
```

最终代码是否记录到某个具体总测试数，以当前 CI/VM 命令真实输出为准；不要复制历史 258 充当本次结果。

## 8. 单 seed 运行

```bash
export DISPLAY=:0
roslaunch mission_control bringup.launch \
  seed:=42 gui:=false interactive:=false \
  2>&1 | tee "$HOME/airhust_eval_seed42.log"
```

实时检查：

| 数据 | 期望 |
| --- | --- |
| `/usb_cam/image_raw`、`/usb_cam/camera_info` | 持续约 30 Hz |
| `/livox/lidar` | 持续出帧 |
| `/pointcloud/obstacles` | 约 10 Hz，frame `map` |
| `/vision/passage_targets` | 约 5 Hz，frame `map` |
| `/vision/recognitions` | 约 5 Hz，frame `map` |
| `/mavros/setpoint_raw/local` | 连续不低于 20 Hz |
| `/mavros/state` | connected/armed/OFFBOARD 时序合理 |
| `/mission/state` | `INIT -> ... -> DONE` |

录包建议：

```bash
rosbag record -O seed42.bag \
  /clock \
  /usb_cam/image_raw /usb_cam/camera_info \
  /livox/lidar \
  /mavros/local_position/pose /mavros/state \
  /mavros/setpoint_raw/local /mavros/setpoint_raw/target_local \
  /pointcloud/obstacles \
  /vision/passage_targets /vision/recognitions \
  /mission/goal /mission/state \
  /gazebo/model_states
```

如果只录最小遥测，必须声明无原图/无 CameraInfo，不能事后重跑图像检测器。

## 9. 三 seed 串行

必须等上一轮 `roslaunch`、Gazebo、PX4 全部退出后，再启动下一轮：

```bash
roslaunch mission_control bringup.launch seed:=42 gui:=false interactive:=false
# 结束后
roslaunch mission_control bringup.launch seed:=7 gui:=false interactive:=false
# 结束后
roslaunch mission_control bringup.launch seed:=2026 gui:=false interactive:=false
```

禁止并行多个 Gazebo。Livox 和相机负载、ROS Master 残留、参数 run_id 都会让并行数据不可解释。

## 10. 日志放行条件

```bash
grep -E 'LAYOUT seed=| -> |SAFE_HOLD|MISSION ABORT' roslaunch.log
grep -q 'LAND -> DONE: Landing completed' roslaunch.log
```

每个 seed 应有：

- 明确的 `LAYOUT seed=...`；
- 正确的 gate1 x/y/run_id 被采纳；
- 完整状态链；
- QR 类别与 PAD 类别匹配；
- `LAND -> DONE`；
- 所有 SAFE_HOLD/恢复原因可解释；
- 视觉无序号缺口、重复 stamp 或长发布缺口；
- setpoint 无长时间停流。

## 11. 异常注入矩阵

| 场景 | 预期 |
| --- | --- |
| FCU state 超时 | SAFE_HOLD；断连/持续不恢复 ABORT |
| pose frame 错误/停发 | SAFE_HOLD |
| setpoint feedback 停发 | SAFE_HOLD；INIT 不切 OFFBOARD |
| 点云 `valid=false`/停流 | CROSS_OBSTACLES SAFE_HOLD |
| 点云有效空数组 | 没有近邻历史时正常前进 |
| passage 停流 | 门状态 SAFE_HOLD |
| passage 可见目标缺失的搜索阶段 | 继续几何搜索 |
| 重复图像 stamp | 不增加门/QR 周期 |
| QR 空数组 | 中断连续计数但不立即误判成功 |
| 错误 PAD 类别 | 不进入 PAD_APPROACH |
| 正确类别但在候选区外 | 拒绝，不降落 |
| GATE_CROSS 横向/高度越窗 | 撤旧路径，SAFE_HOLD，回 GATE_ALIGN |
| SAFE_HOLD 单帧恢复 | 2 s 去抖未完成，不恢复 |
| Service 连续失败 | ABORT |
| map 位置跳变 | ABORT |

“单测/mock 覆盖”不等于所有注入都在最终整机运行。答辩要说明实验层级。

## 12. 常见故障诊断

### 停在 INIT

检查：

```bash
rostopic echo -n1 /mavros/state
rostopic hz /mavros/local_position/pose
rostopic hz /mavros/setpoint_raw/target_local
```

若 setpoint 没有连续 1 s，不切 OFFBOARD 是正确行为。

### 停在 GATE_ALIGN

检查：

- `/mission_layout/gate1` 是否属于当前 run_id；
- gate1 是否合法 map/lane；
- passage 是否约 5 Hz、frame map；
- 当前 kind/index 是否 visible；
- 是否完整 XYZ 到搜索点；
- 是否三个不同 stamp；
- 六点是否耗尽。

不要直接用 Gazebo 真值覆盖任务 goal。

### GATE_CROSS 频繁 SAFE_HOLD

检查：

- 横向是否 >0.35 m；
- 高度是否 >0.15 m 容差；
- passage 流是否闪断；
- 是否重复重入、锚点漂移；
- 是否用最终 #110/#109/#112 代码。

### 第二门错侧

检查视觉 PR #113 是否在代码中；看 gate/2 的 y 是否与当前 lane 一致，不看 visible 单独下结论。

### QR 不确认

检查：

- 是否在 QR 上方目标容差；
- 是否同一 `qr:*`；
- 是否三个不同图像 stamp；
- 空数组是否打断；
- recognition 流是否超时。

### 到达 DONE 但落错

DONE 不是视觉分本身。核对：

- QR 类别；
- pad:<类别>；
- PAD 是否在合法候选区；
- 最新批次是否仍匹配；
- Gazebo 真值落点。

### Livox 无数据

检查模型 `always_on`、GAZEBO_MODEL_PATH、driver、underlay 和 Gazebo 原生扫描订阅。标准 VM 的相机需要有效 DISPLAY。

## 13. 提交证据归档

跨组数据 Release 至少写明：

- PR/commit；
- seed；
- rosbag topic 和时间窗；
- 文件大小；
- SHA-256；
- layout 真值；
- 是否含原图/CameraInfo/Livox/setpoint；
- 录制限制；
- 接收方下载回校验记录。

本地答辩目录建议：

```text
evidence/
├── final-seed42/
├── final-seed7/
├── final-seed2026/
├── seed2-raw-camera/
├── pr113-seed2026/
├── state-summary.txt
└── SHA256SUMS
```

不要把大 bag 提交到 git。

## 14. 提交前 checklist

- [x] 最终生产代码基线为 `ef1e4fb`。
- [x] 最终生产代码与整机候选 `b8afaae` 一致。
- [x] 最终 CI 通过。
- [x] 集成 61/61 和启动契约 6/6 在文档收尾时复跑。
- [x] 核心 seed 42/7/2026 三 seed DONE。
- [x] seed2 原图架次和视觉审计归档。
- [x] 动态门、hint、越窗、#113 有真实证据。
- [x] 10-seed、门环双项、近柱零回波明确标未完成。
- [x] 旧 258 tests、落点、净空明确标历史。
- [x] 文档入口、术语表和模块手册可导航。
- [x] 不提交 build/devel/log/bag/model 大文件。
- [x] 不修改任务书 PDF 和共享接口来实现文档目标。

## 15. 最终放行建议

1. 以 `ef1e4fb` 作为提交主线；
2. 答辩证据以核心三 seed + seed2 原图为主；
3. 主动说明三 seed 不是十 seed；
4. 主动说明门环双项未实现；
5. 主动说明近柱零回波和 #47/#80 的边界；
6. 不再在收尾阶段启动额外 Gazebo 或临时改参数；
7. 现场演示优先跑无 ROS 的集成测试并展示已归档证据。
