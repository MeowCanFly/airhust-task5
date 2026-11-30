# perception_vision

当前实现第五关二维码识别。节点优先使用 pyzbar 解码，OpenCV 作为回退，不需要神经网络模型。图片三分类和门环检测将在后续 PR 中接入同一个节点。

## 依赖

在仓库根目录执行：

```bash
sudo apt-get install libzbar0
python3 -m pip install -r src/perception_vision/requirements.txt
```

OpenCV 与 cv_bridge 由 rosdep 根据 `package.xml` 安装。pyzbar 通过 requirements 安装，用于兼容未链接 QUIRC 的 Ubuntu OpenCV 构建。

## 运行

```bash
roslaunch perception_vision qr.launch
```

输入为 `/usb_cam/image_raw`、`/usb_cam/camera_info` 和 `/mavros/local_position/pose`。输出为 5 Hz 的 `/vision/recognitions`，消息类型为 `mission_msgs/RecognitionResultArray`。

成功时 `label` 为 `qr:doubao`、`qr:qianwen` 或 `qr:pangu`，`pose.position` 是二维码与地面的交点估计，坐标系为 MAVROS `map`。未识别到、输入超时、缺少标定或位姿无效时发布空数组。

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

## 离线测试

```bash
catkin_make run_tests_perception_vision
catkin_test_results
```

测试覆盖三类任务二维码解码、像素中心投影、图像轴方向、无效四元数，以及 ROS 节点的标签输出、map 定位和图像超时清空。
