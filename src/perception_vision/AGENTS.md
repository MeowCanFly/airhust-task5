# perception_vision — Agent 规则

方向：视觉（OpenCV / YOLO）。
职责：识别二维码与图片，发布 /vision/recognition（mission_msgs/RecognitionResult，事件触发）；检测门/环中心，发布 /vision/gate_pose（geometry_msgs/PoseStamped，map 系，5 Hz）。
输入：下视相机图像 topic（以仿真实际输出为准，确认后登记到 docs/interfaces.md）、/mavros/local_position/pose。
节点脚本放 scripts/。模型权重文件禁止提交进仓库（.gitignore 已忽略 *.pt 相关条目），在 README 或本文件写明权重获取方式。
开发时用图像 rosbag 回放验证，不依赖其他队员的模块。接口契约见 docs/interfaces.md，本包不得修改该文件与 mission_msgs。

## 可复用的参考实现（第四关视觉代码）

培训仓库 airhust_tutorial2026_ws 的 3关/airhust_tutorial26_vision_lab/src/vision_mission 是视觉负责人已完成的第四关代码，优先复用：

- scripts/detectors/ 按识别类型分模块（qr / ocr / logo / color / apriltag），通过 create_detector 统一 detect(frame) 接口。新识别需求按同样模式扩展。
- 图像 topic 做成 launch arg + rospy 私参（参考其 mission.launch 的 image_topic）。
- 未识别到也发布空结果，让下游能把该帧视为不匹配。
- 已知坑：catkin_install_python 的中继脚本从 devel/lib 启动，sys.path[0] 不是源码目录。脚本开头需显式 sys.path.insert(0, 脚本所在目录) 才能 import detectors 这类同目录模块。
- 模型权重（best.pt 等）不提交进仓库，在本文件写明获取方式。
