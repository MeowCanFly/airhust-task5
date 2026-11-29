# perception_pointcloud — Agent 规则

方向：点云（PCL / rospy）。
职责：订阅深度相机点云，提取障碍柱，发布 /pointcloud/obstacles（mission_msgs/ObstacleArray，map 系，10 Hz）。
输入：深度相机点云 topic（以仿真中 iris_down_cam 实际输出为准，确认后登记到 docs/interfaces.md）、/mavros/local_position/pose（用于变换到 map 系）。
节点脚本放 scripts/，用 catkin_install_python 安装。开发时用 rosbag 回放或 mock 点云 publisher 验证，不依赖其他队员的模块。
接口契约见 docs/interfaces.md，本包不得修改该文件与 mission_msgs。
