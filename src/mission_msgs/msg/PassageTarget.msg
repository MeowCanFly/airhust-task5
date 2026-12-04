# 门或方环的一个通过目标
string KIND_GATE=gate
string KIND_RING=ring

string kind                  # KIND_GATE 或 KIND_RING
uint32 index                 # 门按 map x 从小到大为 1/2，方环固定为 1
geometry_msgs/Pose pose      # map 系通道中心，局部 +x 指向期望通过方向
bool visible                 # false 时 pose 仅为历史估计，不得开始/恢复对齐；已锁存的有界 commit 穿越可继续
float32 confidence           # 0~1
