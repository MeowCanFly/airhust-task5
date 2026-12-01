cmake_minimum_required(VERSION 3.0.2)
project(mission_control)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  mission_msgs
  rospy
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs mavros_msgs mission_msgs rospy std_msgs
)

catkin_install_python(PROGRAMS scripts/mission_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
