# 二维码/图片识别结果（草案，改动需接口评审）
std_msgs/Header header       # frame_id 为 pose 所在坐标系，约定 map
string label                 # 识别类别，如 qr:doubao / pad:pangu
float32 confidence           # 0~1
geometry_msgs/Pose pose      # 目标位姿
