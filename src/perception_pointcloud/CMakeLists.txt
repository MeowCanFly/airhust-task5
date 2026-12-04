cmake_minimum_required(VERSION 3.0.2)
project(perception_pointcloud)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  livox_ros_driver2
  mission_msgs
  pcl_ros
  roscpp
)
find_package(PCL REQUIRED COMPONENTS common filters segmentation kdtree)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs livox_ros_driver2 mission_msgs pcl_ros roscpp
  DEPENDS PCL
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_library(obstacle_extractor src/obstacle_extractor.cpp)
target_link_libraries(obstacle_extractor ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(obstacle_extractor ${catkin_EXPORTED_TARGETS})

add_executable(pointcloud_node src/pointcloud_node.cpp)
target_link_libraries(pointcloud_node obstacle_extractor ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(pointcloud_node ${catkin_EXPORTED_TARGETS})

add_executable(mock_pointcloud_publisher src/mock_pointcloud_publisher.cpp)
target_link_libraries(mock_pointcloud_publisher ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(mock_pointcloud_publisher ${catkin_EXPORTED_TARGETS})

install(TARGETS obstacle_extractor pointcloud_node mock_pointcloud_publisher
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(obstacle_extractor_test test/obstacle_extractor_test.cpp)
  if(TARGET obstacle_extractor_test)
    target_link_libraries(obstacle_extractor_test
      obstacle_extractor ${catkin_LIBRARIES} ${PCL_LIBRARIES})
    add_dependencies(obstacle_extractor_test ${catkin_EXPORTED_TARGETS})
  endif()

  add_rostest_gtest(pointcloud_node_test
    test/pointcloud_node.test test/pointcloud_node_test.cpp)
  if(TARGET pointcloud_node_test)
    target_link_libraries(pointcloud_node_test ${catkin_LIBRARIES} ${PCL_LIBRARIES})
    add_dependencies(pointcloud_node_test ${catkin_EXPORTED_TARGETS})
    add_dependencies(pointcloud_node_test pointcloud_node)
  endif()

  add_rostest_gtest(mock_near_arc_node_test
    test/mock_near_arc_node.test test/mock_near_arc_test.cpp)
  if(TARGET mock_near_arc_node_test)
    target_link_libraries(mock_near_arc_node_test ${catkin_LIBRARIES})
    add_dependencies(mock_near_arc_node_test ${catkin_EXPORTED_TARGETS})
    add_dependencies(mock_near_arc_node_test pointcloud_node mock_pointcloud_publisher)
  endif()
endif()
