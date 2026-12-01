cmake_minimum_required(VERSION 3.0.2)
project(planning_avoidance)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  mavros_msgs
  mission_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs mavros_msgs mission_msgs
)

# 节点脚本入口。
catkin_install_python(PROGRAMS
  scripts/avoidance_node.py
  scripts/mock_inputs.py
  scripts/selfcheck.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# apf_core.py 是模块不是节点，刻意不用 catkin_install_python：
# 它会给每个 PROGRAMS 生成中继脚本，而中继把源码 exec 进单独的 context 字典，
# 用 import 拿到的是中继而不是模块属性。这里在 install 空间只做普通拷贝；
# devel 空间里节点被中继时 __file__ 仍指向源码路径，节点按 __file__ 所在目录
# 找 apf_core.py，无需额外安装（两条路径均已用真实 catkin 中继模板实测）。
install(FILES scripts/apf_core.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  # 纯 Python 单测，不需要 roscore / gazebo：
  # catkin_make run_tests，或直接 python3 tests/test_apf_core.py
  # test_layout_regression 默认在仓库内找上游布局库，找不到自动跳过；
  # 也可用环境变量 AIRHUST_PILLAR_LAYOUTS 指定路径。
  catkin_add_nosetests(tests/test_apf_core.py)
  catkin_add_nosetests(tests/test_avoidance_node.py)
  catkin_add_nosetests(tests/test_layout_regression.py)
  catkin_add_nosetests(tests/test_selfcheck.py)
endif()