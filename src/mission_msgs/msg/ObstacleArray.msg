# 圆柱障碍物列表
std_msgs/Header header       # frame_id 为 map，stamp 为本次处理对应的 ROS 时间
bool valid                   # false 时 obstacles 无效，下游必须安全悬停
Obstacle[] obstacles         # valid=true 且为空时才表示未检测到障碍物
