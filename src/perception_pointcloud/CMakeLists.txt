cmake_minimum_required(VERSION 3.0.2)
project(perception_pointcloud)

find_package(catkin REQUIRED COMPONENTS rospy)

catkin_package()

# 节点脚本放入 scripts/ 后在此登记，例如：
# catkin_install_python(PROGRAMS scripts/pointcloud_node.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
