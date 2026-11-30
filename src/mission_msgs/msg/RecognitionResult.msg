# 单个二维码或图片识别结果
std_msgs/Header header       # frame_id 为 map，stamp 为图像对应的 ROS 时间
string label                 # qr:<类别> 或 pad:<类别>，类别为 doubao/qianwen/pangu
float32 confidence           # 0~1
geometry_msgs/Pose pose      # map 系目标中心，地面目标只使用 position
