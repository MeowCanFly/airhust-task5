# 同一感知周期内跟踪的门和方环目标
std_msgs/Header header       # frame_id 为 map，stamp 为本次处理的 ROS 时间
PassageTarget[] targets      # 空数组表示没有跟踪目标，kind+index 必须唯一
