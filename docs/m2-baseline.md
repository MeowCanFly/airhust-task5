# M2 仿真与公共数据基线

> 负责人：@HZ7-cat（集成方向）
> 关联 issue：#9。本文记录标准 VM 中实测的传感器契约、公共 rosbag 数据集与已知问题，
> 供点云 / 视觉 / 避障三个方向做离线开发与回归。
> 本文是集成方向维护的基线文档，不是接口契约；接口定义以 `docs/interfaces.md` 为准。

> **状态：初始基线历史归档。** 本文保留 M2 早期环境测量和已知问题，便于解释设计过程。
> Livox 持续出帧、门环搜索和最终三 seed 闭环已由后续代码与
> `src/mission_control/docs/validation.md` 的最终记录解决；提交评测以最终记录为准。

## 1. 仿真环境

- 镜像 / 环境：Ubuntu 20.04 + ROS Noetic + PX4 SITL + Gazebo Classic。
  术语区分：Livox 是激光雷达品牌，Ubuntu 是 Linux 发行版，ROS 是中间件，Gazebo 是仿真器。
- 启动命令：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=42
```

- `gui:=false` 走 headless，只启 `gzserver`，避免 `gzclient` 在 VM 里崩溃。
- SSH 中若相机话题缺失，在标准 VM 可指定可用的 X11 显示，例如在启动 Gazebo 前执行 `export DISPLAY=:0`。
- 每次新开终端须重新 source ROS 并导出 `AIRHUST_PX4_DIR` / `ROS_PACKAGE_PATH` /
  `GAZEBO_*_PATH` / `LD_LIBRARY_PATH`（见根 `AGENTS.md`）。
- `/mission/qr_text` 是随机生成节点发布的二维码真值，**只作测试断言参照**，
  识别与任务控制节点禁止订阅。

## 2. 输入传感器 topic（VM 实测）

| Topic | 消息类型 | frame | 配置频率 | 实测频率 | 状态 |
| --- | --- | --- | --- | --- | --- |
| /usb_cam/image_raw | sensor_msgs/Image | down::camera_link | 30 Hz | ≈30 Hz（末值 32.8，窗口 30–33.9） | 640×480，正常 |
| /usb_cam/camera_info | sensor_msgs/CameraInfo | down::camera_link | 30 Hz | ≈30 Hz（末值 29.99） | 与图像配套 |
| /livox/lidar | livox_ros_driver2/CustomMsg | laser_livox | 10 Hz | 默认无帧，临时启动原生订阅后约 4.3 Hz（墙钟） | 见第 5 节 |
| /livox/imu | sensor_msgs/Imu | imu_base_link | 200 Hz | ≈200 Hz（末值 199.98） | 正常 |
| /mavros/local_position/pose | geometry_msgs/PoseStamped | map | MAVROS 默认 | ≈30 Hz（末值 29.99） | 正常 |
| /mavros/state | mavros_msgs/State | — | MAVROS 默认 | ≈1 Hz（末值 1.12） | 正常 |

相机内参：`fx = fy = 385.360084`，`cx = 320.5`，`cy = 240.5`；
畸变：`[0.01401476, 0.01596416, -0.00489736, 0.00298071, 0.25648364]`。
相机相对 `base_link` 安装位姿 `(0, 0, -0.1, 0, 1.5708, 0)`，朝正下方。
Livox 相对 `base_link` 位于 `(-0.025, 0, 0.13)`。

坐标转换：`x_map ≈ x_world + 9.5`，`y_map ≈ y_world + 4`（Gazebo world 为测试真值）。
注意：改变出生点 / 初始位姿后，不得沿用默认 map 偏移，需重新换算。

实测频率填表命令（仿真运行时，每条跑 10 秒）：

```bash
timeout 10s rostopic hz /usb_cam/image_raw
timeout 10s rostopic hz /usb_cam/camera_info
timeout 10s rostopic hz /livox/imu
timeout 10s rostopic hz /mavros/local_position/pose
timeout 10s rostopic hz /mavros/state
```

实测记录（2026-12-01，seed=42，`timeout 10s rostopic hz` 末值）：

| Topic | 末值 | 备注 |
| --- | --- | --- |
| /usb_cam/image_raw | 32.836 Hz | 窗口内 30.1–33.9 Hz 波动 |
| /usb_cam/camera_info | 29.989 Hz | 稳定 ≈30 Hz |
| /livox/imu | 199.979 Hz | 稳定 ≈200 Hz |
| /mavros/local_position/pose | 29.995 Hz | 稳定 ≈30 Hz |
| /mavros/state | 1.117 Hz | 随后 `no new messages`，≈1 Hz |

frame 核对：

```bash
rosrun tf tf_echo base_link down::camera_link
rosrun tf tf_echo map base_link
rostopic echo -n1 /livox/imu | grep frame_id
```

## 3. 公共 rosbag 数据集

存放位置：VM 的 `~/datasets/airhust_task5/`（仓库外，禁止提交大文件）。
获取方式：当前为该 VM 本地路径，尚未上传到共享盘；三人若需使用请向集成负责人索取拷贝。

| 文件 | 大小 | 时长 | seed | 二维码真值 | SHA-256 |
| --- | --- | --- | --- | --- | --- |
| seed42.bag | 860 MB | 32.2 s | 42 | doubao | `75601e05ae3b6598416e4b8ca4a818e99381affb280897556725be8587fe9868` |
| seed7.bag | 1.0 GB | 38.7 s | 7 | qianwen | `5e506917593a3fd46e990891e3f22b825b3f2cc8684d22df824071ee3d92e26b` |
| seed2026.bag | 1.3 GB | 48.5 s | 2026 | 见 layout_truth.txt | `6de446b458725f12697d98efb33f0b3502ab9643724abb0786f522eedab7f9a8` |

录制 topic：

```text
/usb_cam/image_raw  /usb_cam/camera_info  /livox/lidar  /livox/imu
/mavros/local_position/pose  /mavros/state  /mission/qr_text  /tf  /tf_static
```

seed42.bag 实测消息数（9387 条）：

| Topic | 消息数 |
| --- | --- |
| /livox/imu | 6437 |
| /usb_cam/image_raw | 974 |
| /usb_cam/camera_info | 974 |
| /mavros/local_position/pose | 968 |
| /mavros/state | 33 |
| /tf_static | 1 |
| /livox/lidar | 0（未录到，原因待排查） |
| /mission/qr_text | 0（见第 5 节） |
| /tf | 0（原因待排查） |

seed7.bag 实测消息数（11310 条）：`/livox/imu` 7737、`/usb_cam/image_raw` 1185、
`/usb_cam/camera_info` 1185、`/mavros/local_position/pose` 1162、`/mavros/state` 40、
`/tf_static` 1；`/livox/lidar`、`/mission/qr_text`、`/tf` 均 0。

seed2026.bag 实测消息数（14136 条）：`/livox/imu` 9679、`/usb_cam/image_raw` 1476、
`/usb_cam/camera_info` 1476、`/mavros/local_position/pose` 1454、`/mavros/state` 50、
`/tf_static` 1；`/livox/lidar`、`/mission/qr_text`、`/tf` 均 0。

三个 bag 的消息类型集合一致：`geometry_msgs/PoseStamped`、`mavros_msgs/State`、
`sensor_msgs/CameraInfo`、`sensor_msgs/Image`、`sensor_msgs/Imu`、`tf2_msgs/TFMessage`。

**场景覆盖限制**：三个 bag 均在默认出生点 `(-9.5, -4, 0.1)` 静止录制，
无人机未起飞、未移动，**不包含穿越门 / 环、二维码与图片识别的飞行轨迹**。
仅可用于静态传感器数据回放与坐标系核对，不能用于验证穿门闭环。

元数据与完整性核对命令：

```bash
ls -lh ~/datasets/airhust_task5/
for b in seed42 seed7 seed2026; do rosbag info ~/datasets/airhust_task5/$b.bag; done
sha256sum ~/datasets/airhust_task5/*.bag
rostopic echo -b ~/datasets/airhust_task5/seed42.bag -n1 /tf_static
```

实测确认：`/tf_static` 的那 1 条消息**不含相机外参**，只有三对 MAVROS 坐标系变换：
`map → map_ned`、`odom → odom_ned`（均为 x=y=0.7071 的 180° 旋转），
`base_link → base_link_frd`（x=1.0 的 180° 旋转）。因此相机外参不能从 bag 的 TF 里读，
须以模型 SDF / `docs/interfaces.md` 记录的 `(0, 0, -0.1, 0, 1.5708, 0)` 为准。

离线回放（回放前需开启仿真时钟）：

```bash
rosparam set use_sim_time true
rosbag play --clock ~/datasets/airhust_task5/seed42.bag
```

版本信息（2026-12-01 VM 实测）：

| 项 | 版本 |
| --- | --- |
| 代码（录制 bag 时所在分支） | `9207e4a`，`main` |
| PX4 | `v1.13.0-beta1-1259-g79c55614d8`（commit `79c55614d8`） |
| Gazebo | `11.15.1`（Gazebo Classic） |

### seed 42 独立点云补录

2026-12-01 在当前联调 VM 用 Gazebo 原生扫描订阅唤起 Livox 出帧。录制时无人机停在默认出生点。
运行代码为 149313e，仿真包与 main 的 c9fdd74 相同。

| 文件（联调 VM） | 时长 | 大小 | SHA-256 |
| --- | --- | --- | --- |
| /home/airhust/datasets/airhust_task5/seed42-livox.bag | 15.0 s（仿真时间） | 51.0 MB（LZ4） | abd420617e4abf94b9cdbf1700eab387aee3b39226c955a63f590ad05aafa99e |

共 151 帧 /livox/lidar，均为 laser_livox，每帧 24,000 个点，其中非零坐标的回波为 17,165–19,259 个。
同时录到 /livox/imu 2,999 条、/mavros/local_position/pose 450 条、/tf 151 条和 /tf_static 1 条。
该样本适用于点云消息回放和坐标系核对。障碍区覆盖、多 seed 点云与飞行中的检测表现仍待验证。
原有三个静态 bag 由集成负责人保管，本次联调 VM 的该目录起初不存在。

## 4. 布局真值

文件：`~/datasets/airhust_task5/layout_truth.txt`，4 行：

1. seed=42 第一次
2. seed=42 第二次（与第一次逐字符一致，验证可复现）
3. seed=7
4. seed=2026

每行格式：`LAYOUT seed=<N> pillars=[...] doors=[...] ring=(x, y) qr=<内容> pads={...}`。
`doors` 二元组为 `(x, 门型编号)`，门型 0=左 / 1=中 / 2=右；
`pads` 字典为 `{模型名: y 坐标}`，三张图片 x 均为 5.5。

用途：三个方向的离线验证参照——点云对柱子坐标、视觉对二维码与图片位置、
避障对障碍物与碰撞判断。

复现验证（去掉时间戳、并先确认日志非空，避免空日志误判）：

```bash
set -euo pipefail
layout() { grep -m1 "LAYOUT seed=$2 " "$1" | sed 's/.*LAYOUT seed/LAYOUT seed/'; }
a=$(layout /tmp/seed42_a.log 42)
b=$(layout /tmp/seed42_b.log 42)
c=$(layout /tmp/seed7.log 7)
test -n "$a" && test -n "$b" && test -n "$c"
[[ "$a" == "$b" ]]
[[ "$a" != "$c" ]]
echo 'same-seed OK; diff-seed OK'
```

## 5. 已知问题

- **原有三个 bag 的 `/livox/lidar` 均为 0 条**。标准 VM 上加载 `~/airhust_ws/devel/setup.bash` 后，
  ROS 可以解析 `livox_ros_driver2/CustomMsg`，且确认 `/gazebo` 已注册发布者。单独订阅 ROS 话题时，
  60 秒内无帧。启动 Gazebo 原生扫描订阅后，ROS 端恢复出帧，原生订阅退出后再次断流。
  复测收到的帧为 `laser_livox`，每帧 24,000 点，约 4.3 Hz（墙钟）。插件的长期修复仍待排查。

  临时联调或补录时，在 Gazebo 启动后查找并持续订阅原生扫描话题（另开终端验证 ROS 出帧）：

  ```bash
  scan_topic=$(gz topic -l | grep -m1 '/laser_livox/scan$')
  if [ -n "$scan_topic" ]; then gz topic -z "$scan_topic"; fi
  ```

  保持此进程运行，确认 `rostopic hz --wall-time /livox/lidar` 已收到消息，再启动 rosbag 录制。
  已核对 seed 42 的独立点云补录，见第 3 节。 [复测记录](https://github.com/MeowCanFly/airhust-task5/issues/33#issuecomment-7297515287)
- **`/mission/qr_text` 0 条**：`spawner` 以 `latch=true` 发布一次后退出。
  ROS1 latch 由发布端保存，发布端退出后，后启动的 record 无法取得该消息；
  若 record 在发布前已订阅则可以录到。真值以对应 seed 的 `layout_truth.txt` 为准。
- **`/tf` 0 条 / `/tf_static` 1 条**：`/tf` 无数据的原因待排查；飞机静止并不意味着动态 TF 应停止发布，
  需检查 TF broadcaster（注意 `/mavros/local_position/tf/send` 为 false）。
  已确认 `/tf_static` 那 1 条只含 `map → map_ned`、`odom → odom_ned`、`base_link → base_link_frd`
  三对坐标系变换，**不含相机外参**；相机安装位姿以模型 SDF / `docs/interfaces.md` 为准。
- **`gzclient` 崩溃**：用 `gui:=false` 规避。

## 6. 门 / 环可观测性与主线选择

已有仿真回放与 SITL 结果见 `src/perception_vision/README.md`，结论直接引用，不重复造：

- 回放：110 帧覆盖三种门型、同帧双门、不同高度和横向偏移；56 个有效门观测、
  14 个有效环观测的水平位置最大误差分别为 2.2 cm 和 3.5 cm。
- 门：机体高度 1.8–2.7 m、门前 0.5–1.0 m、横向偏差约 0.3 m 内可稳定定位；
  接近门平面（距平面 < 0.12 m）时大量失锁。
- 环：机体高度 2.0–2.7 m、环前 0.6–0.9 m 可定位；接近环心高度时经常失锁。
- **主线选择：优先穿门，方环保留为备选。** 整段闭环穿越的持续可见性仍待验证，
  且 `visible=false` 即暂停的接口需在穿门闭环中解决贴近门平面失锁问题。

补充静态采样覆盖 seed 42、3、6。使用 Gazebo 下视图像和固定测试位姿，机体高度 2.4 m。
两道门可见 154/154 次，有效水平误差最大 2.9 cm；方环可见 60/65 次，有效水平误差最大 3.8 cm。
移出测试目标视野后，可见 0/85 次。飞行高度下的实时 MAVROS 位姿和闭环穿越另行验收。

seed42 门环真值（来自第 4 节）：

- 第一门 `x=-0.889`，门型 2（右门），通道 y∈[-3, -2]，中心 y=-2.5
- 第二门 `x=2.0`，门型 1（中门），通道 y∈[-2, -1]，中心 y=-1.5
- 方环中心 `(-0.39, -5.08)`

采样位姿（Gazebo world 坐标，通过 launch 的 x/y/z 参数设置；**仅为采图位姿，不是穿越轨迹**）：

```bash
# 第一门前（x=-0.889 前方约 0.6 m，对准通道中心 y=-2.5）
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=42 \
  x:=-1.5 y:=-2.5 z:=2.2

# 方环前（环心 x=-0.39 前方约 0.7 m）
roslaunch airhust_complete_mission mission.launch gui:=false interactive:=false seed:=42 \
  x:=-1.1 y:=-5.08 z:=2.2
```

上述结论来自视觉方向的离线回放与预设采样点 SITL，不是本 bag 的产物；
当前公共 bag 不含飞行观测，门环持续可观测性需在 #11 / #12 闭环测试中补齐。

## 7. 视觉模型获取位置

第五关任务书第 4.4 节“模型在……”之后缺路径。已由 @Citrate657 在 #30 解决并随仓库发布：

- 文件：`src/perception_vision/models/pad-yolo26n.onnx`
- 格式：ONNX opset 12，640×640 输入，类别顺序 `doubao`、`pangu`、`qianwen`
- SHA-256：`6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9`
- 用法：`python3 -m pip install -r src/perception_vision/requirements-yolo.txt` 后 `roslaunch perception_vision pad.launch`
- 训练与对照：`src/perception_vision/training/pad/model-comparison.md`
