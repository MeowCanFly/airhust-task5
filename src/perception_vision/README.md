# perception_vision

当前实现第五关二维码识别、YOLO26n ONNX 三分类图片识别和仿真门环定位。二维码优先使用 pyzbar，OpenCV 作为回退。

- [答辩与代码讲解手册](docs/defense-guide.md) 从 ROS 基础、算法图解和参数读起，附答辩问答、五分钟讲稿及演示步骤。
- [最终交接与验收材料](docs/final-handoff.md) 收录真实回放、闭环复飞、证据下载和 SHA-256。

## 依赖

在仓库根目录执行：

```bash
sudo apt-get install libzbar0
python3 -m pip install -r src/perception_vision/requirements.txt
python3 -m pip install -r src/perception_vision/requirements-yolo.txt
```

OpenCV 与 cv_bridge 由 rosdep 根据 `package.xml` 安装。pyzbar 通过 requirements 安装，用于兼容未链接 QUIRC 的 Ubuntu OpenCV 构建。`requirements-yolo.txt` 固定 Ultralytics 8.4.216 并安装 ONNX Runtime。

首选模型为 `models/pad-yolo26n.onnx`，已随仓库提交，克隆后可直接用于验收。备用模型为 `models/pad-yolov8n.onnx`，继续保留在本机忽略目录。模型来源、指标和 SHA-256 见 `models/README.md`，训练与版本对照见 `training/pad/model-comparison.md`。

## 运行

```bash
roslaunch perception_vision qr.launch

# 同时启用二维码、YOLO26n 图片识别和门环定位
roslaunch perception_vision pad.launch

# 调试门环定位，无需加载 YOLO
roslaunch perception_vision passage.launch
rostopic echo /vision/passage_targets
```

输入为 `/usb_cam/image_raw`、`/usb_cam/camera_info` 和 `/mavros/local_position/pose`。输出为 5 Hz 的 `/vision/recognitions`，消息类型为 `mission_msgs/RecognitionResultArray`。

二维码的 `label` 为 `qr:<类别>`，图片检测为 `pad:<类别>`，类别均为 `doubao`、`qianwen` 或 `pangu`。`pose.position` 是目标中心与地面的交点估计，坐标系为 MAVROS `map`。未识别到、输入超时、缺少标定或位姿无效时发布空数组。相同 label 在同一帧保留最高置信度结果。

图片框触及相机边界时默认不用于发布地面位置。若同一类别在 1.3 s 内刚有一帧完整框，当前裁切框仍保持高置信度、与上一框明显重叠，且用当前位姿投影后的地图中心距最近完整框的中心不超过 0.35 m，则允许继续输出，最多延长 8 个新图像周期。超出这些条件时丢弃该 PAD 候选，同周期的其他有效候选仍可发布。

## 门环输出

`/vision/passage_targets` 以 5 Hz 发布 `mission_msgs/PassageTargetArray`。门按 map x 从小到大编号 1、2，方环编号 1。位姿局部 +x 指向 map +x。目标失去可靠观测后保留最近一次位置并置 `visible=false`、`confidence=0`，供下游判断失锁。尚未观测到目标时发布空数组。

检测器用 Gazebo 下视相机的针孔投影比对门墙底边、方环下梁及支腿边缘。候选范围来自第五关地图的几何尺寸和随机区间，中心来自图像匹配。门的通过高度默认 1.0 m，方环中心高度来自模型尺寸，位于地面上方 1.2 m。名义地图偏移 `passage_map_offset` 默认 `[9.5, 4.0, 0.0]`，可按场地原点校准。图像与最近一条 map 位姿的时间差默认最多 0.10 s。

### 仿真回放结果

- 在同一个 Gazebo 实例采集 seed 42 及按 seed 0、3、6 重摆的门环图像。110 帧回放使用由仿真采样位姿换算的 map 位姿，覆盖三种门型、同帧双门、不同高度和横向偏移。56 个有效门观测、14 个有效环观测的水平位置最大误差分别为 2.2 cm 和 3.5 cm。该误差基于仿真采样位姿，未包含飞行中 MAVROS 的定位误差。`test/data/` 下的两帧图像用于回归测试中心、ID 及输入超时后的可见性。
- 门在机体高度 1.8–2.7 m、门前约 0.5–1.0 m、横向偏差约 0.3 m 内的多个采样点成功定位。seed 42 在门平面附近仍掉帧，1.0 m 高度正对门的采样大多失锁。门中心高度可通过 `gate_center_height` 设置，穿越高度与对齐阈值仍需在闭环中验证。
- 方环在机体高度 2.0–2.7 m、环前 0.6–0.9 m 的采样中能定位。接近环心高度时经常失锁，高空远距离估计也会受投影分辨率影响。建议先联调穿门，方环保留为备选。上述检测范围为采样结果，整段穿越持续可见性待验证。

### SITL 实时位姿联调

seed 42 使用 PX4 SITL 飞过两道门前后的预设采样点，视觉节点同时接收 Gazebo 相机和实时 MAVROS 位姿。第一道门在距门平面 0.28–0.83 m 的四个门前采样点均连续输出，共 28/28 次。接近门平面时，距平面不超过 0.12 m 的三个采样点共 0/22 次。越过门后 0.26 m 处恢复为 6/6 次。

第二道门在原配置的飞行采样中失锁。将门墙长边匹配的容差从 6 px 调到 10 px 后，用同一次飞行录下的图像和 MAVROS 位姿回放。第二道门在 `map x=10.55–11.18` 区间有效 47/53 帧，输出中心 x 为 11.40–11.50 m。继续接近门平面时，`map x>11.18` 至 11.55 m 区间仅 1/47 帧有效。飞行使用预设采样点，门环观测没有参与控制。根据现有 `visible=false` 即暂停的接口，穿门闭环还需解决贴近门平面时的失锁。

## 参数

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| image_topic | /usb_cam/image_raw | 下视相机图像 |
| camera_info_topic | /usb_cam/camera_info | 相机内参 |
| pose_topic | /mavros/local_position/pose | 无人机 map 位姿 |
| result_topic | /vision/recognitions | 识别结果 |
| ground_z | 0.0 | 地面在 map 中的高度 |
| camera_translation | [0, 0, -0.1] | 相机相对 base_link 的平移 |
| camera_rpy | [0, 1.5708, 0] | 相机相对 base_link 的 RPY |
| process_rate | 5.0 | 每秒处理与发布次数 |
| image_timeout | 0.5 | 图像有效时限，秒 |
| pose_timeout | 0.5 | 位姿有效时限，秒 |
| pad_enabled | false | 是否加载 YOLO 图片检测器 |
| pad_model_path | 空 | ONNX 路径，pad.launch 已填默认值 |
| pad_confidence | 0.5 | YOLO 置信度阈值 |
| pad_track_age | 1.3 | 裁切框仅可从最近完整框延续的最长图像时间，秒 |
| pad_track_max_frames | 8 | 裁切框最多连续延长的图像周期数 |
| pad_track_min_confidence | 0.80 | 裁切框延续所需最低 YOLO 置信度 |
| pad_track_max_center_jump | 0.35 | 裁切框中心距最近完整框地图中心的最大距离，米 |
| pad_track_min_iou | 0.20 | 裁切框与上一框最小 IoU |
| pad_device | cpu | 推理设备 |
| pad_imgsz | 640 | YOLO 输入尺寸 |
| passage_enabled | false | 启用门环定位，pad.launch 和 passage.launch 默认开启 |
| passage_map_offset | [9.5, 4.0, 0.0] | 仿真场地到 MAVROS map 的名义平移，米 |
| gate_center_height | 1.0 | 门的通过中心距地高度，米 |
| passage_pose_skew | 0.1 | 门环定位允许的图像与位姿最大时间差，秒 |

## 离线测试

```bash
catkin_make run_tests_perception_vision
catkin_test_results
```

测试覆盖模型 SHA-256、三类任务二维码解码、YOLO 结果包装、像素中心投影、图像轴方向、无效四元数，以及 ROS 节点的标签输出、map 定位和图像超时清空。模型和 Ultralytics 都存在时还会运行真实 YOLO 的三类图片与空地面 ROS 集成测试，缺少推理依赖时自动跳过该项。
