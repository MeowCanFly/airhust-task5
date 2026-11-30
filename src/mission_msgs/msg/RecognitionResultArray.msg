# 同一图像周期内的全部有效识别结果
std_msgs/Header header       # frame_id 为 map，stamp 为图像对应的 ROS 时间
RecognitionResult[] results  # 空数组表示没有有效结果，每种 label 至多一项
