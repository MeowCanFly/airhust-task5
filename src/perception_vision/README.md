# perception_vision

当前实现第五关二维码识别和 YOLO26n ONNX 三分类图片识别。二维码优先使用 pyzbar，OpenCV 作为回退。门环检测将在后续 PR 中接入同一个节点。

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

# 同时启用二维码和 YOLO26n 图片识别
roslaunch perception_vision pad.launch
```

输入为 `/usb_cam/image_raw`、`/usb_cam/camera_info` 和 `/mavros/local_position/pose`。输出为 5 Hz 的 `/vision/recognitions`，消息类型为 `mission_msgs/RecognitionResultArray`。

二维码的 `label` 为 `qr:<类别>`，图片检测为 `pad:<类别>`，类别均为 `doubao`、`qianwen` 或 `pangu`。`pose.position` 是目标中心与地面的交点估计，坐标系为 MAVROS `map`。未识别到、输入超时、缺少标定或位姿无效时发布空数组。相同 label 在同一帧保留最高置信度结果。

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
| pad_device | cpu | 推理设备 |
| pad_imgsz | 640 | YOLO 输入尺寸 |

## 离线测试

```bash
catkin_make run_tests_perception_vision
catkin_test_results
```

测试覆盖模型 SHA-256、三类任务二维码解码、YOLO 结果包装、像素中心投影、图像轴方向、无效四元数，以及 ROS 节点的标签输出、map 定位和图像超时清空。模型和 Ultralytics 都存在时还会运行真实 YOLO 的三类图片与空地面 ROS 集成测试，缺少推理依赖时自动跳过该项。
