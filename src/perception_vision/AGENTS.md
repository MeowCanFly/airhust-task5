# perception_vision — Agent 规则

方向：视觉（OpenCV / YOLO）。
职责：按接口 v1 以 5 Hz 发布 /vision/recognitions（RecognitionResultArray）与 /vision/passage_targets（PassageTargetArray）。当前 vision_node.py 已实现 QR 解码和 map 地面定位，图片识别与门环检测后续在同一节点扩展。
输入：/usb_cam/image_raw、/usb_cam/camera_info、/mavros/local_position/pose。二维码优先使用 pyzbar，OpenCV 作为回退，无需模型权重。
节点脚本放 scripts/。自训模型权重文件禁止提交进仓库，在 README 或本文件写明训练与部署方式。
开发时用图像 rosbag 回放验证，不依赖其他队员的模块。接口契约见 docs/interfaces.md，本包不得修改该文件与 mission_msgs。

## 可复用的参考实现（第四关视觉代码）

培训仓库 airhust_tutorial2026_ws 的 3关/airhust_tutorial26_vision_lab/src/vision_mission 是视觉负责人已完成的第四关代码，优先复用：

- scripts/detectors/ 按识别类型分模块（qr / ocr / logo / color / apriltag），通过 create_detector 统一 detect(frame) 接口。新识别需求按同样模式扩展。
- 图像 topic 做成 launch arg + rospy 私参（参考其 mission.launch 的 image_topic）。
- 未识别到也发布空结果，让下游能把该帧视为不匹配。
- 已知坑：catkin_install_python 的中继脚本从 devel/lib 启动，sys.path[0] 不是源码目录。脚本开头需显式 sys.path.insert(0, 脚本所在目录) 才能 import detectors 这类同目录模块。
- 模型权重（best.pt 等）不提交进仓库，在本文件写明自训与部署方式。
- 运行二维码节点：`roslaunch perception_vision qr.launch`。离线测试：`catkin_make run_tests_perception_vision && catkin_test_results`。
- Python 依赖见 `requirements.txt`，pyzbar 还需要系统包 `libzbar0`。
