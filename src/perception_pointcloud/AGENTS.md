# perception_pointcloud — Agent 规则

方向：点云（C++ / PCL / roscpp）。

职责：订阅 `/livox/lidar`（`livox_ros_driver2/CustomMsg`），提取障碍柱，发布 `/pointcloud/obstacles`（`mission_msgs/ObstacleArray`，map 系，10 Hz）。

输入：`/livox/lidar`、`/mavros/local_position/pose`。使用本包登记的 Livox 外参和 MAVROS 位姿转换到 map，不使用 Gazebo 真值。输入中断、位姿失效或处理失败时持续发布 `valid=false`。

实现：复用第三关的 CropBox、VoxelGrid、统计去噪、KdTree 欧氏聚类管线，再执行圆柱拟合。算法位于 `src/obstacle_extractor.cpp`，ROS 节点位于 `src/pointcloud_node.cpp`，不得跨包 import 或读取其他包源码常量。

C++ 可执行文件保留历史名称 `pointcloud_node.py`，以兼容 `mission_control/bringup.launch`；不要新增同名 Python 节点。

验证：`catkin_make` 必须通过。算法和 ROS 失败语义分别由 `test/obstacle_extractor_test.cpp`、`test/pointcloud_node_test.cpp` 覆盖。开发时用本包 mock 或仓库外 rosbag 验证，不依赖其他队员模块。

接口契约见 `docs/interfaces.md`，本包不得修改该文件与 `mission_msgs`。
