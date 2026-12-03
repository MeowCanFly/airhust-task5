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
  scripts/detectors/middle_gate.py
  scripts/detectors/pad.py
  scripts/detectors/passage.py
  scripts/detectors/qr.py
  scripts/detectors/ring_feet.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}/detectors)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
install(DIRECTORY models/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/models
  OPTIONAL)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/qr_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/qr_node.test)
  catkin_install_python(PROGRAMS test/passage_node.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  add_rostest(test/passage_node.test)
  execute_process(
    COMMAND ${PYTHON_EXECUTABLE} -c "import ultralytics"
    RESULT_VARIABLE ULTRALYTICS_IMPORT_RESULT
    OUTPUT_QUIET
    ERROR_QUIET)
  if(ULTRALYTICS_IMPORT_RESULT EQUAL 0 AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/models/pad-yolo26n.onnx")
    catkin_install_python(PROGRAMS test/pad_node.py
      DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
    add_rostest(test/pad_node.test)
  endif()
endif()
