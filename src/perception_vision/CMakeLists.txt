cmake_minimum_required(VERSION 3.0.2)
project(perception_vision)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  mission_msgs
  rospy
  sensor_msgs
  std_msgs
)

catkin_package(CATKIN_DEPENDS
  cv_bridge
  geometry_msgs
  mission_msgs
  rospy
  sensor_msgs
  std_msgs
)

catkin_install_python(PROGRAMS scripts/vision_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(FILES scripts/qr_geometry.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES
  scripts/detectors/__init__.py
  scripts/detectors/qr.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/detectors)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/qr_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/qr_node.test)
endif()
