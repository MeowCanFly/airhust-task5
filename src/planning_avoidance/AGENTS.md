# planning_avoidance — Agent 规则

方向：避障（人工势场法）。
职责：订阅 /pointcloud/obstacles 与 /mission/goal，用 APF 生成避障控制指令，发布 /mavros/setpoint_raw/local（mavros_msgs/PositionTarget，≥20 Hz，PX4 OFFBOARD 要求 >2 Hz）。
输入还包括 /mavros/state 与 /mavros/local_position/pose。
注意：setpoint 流必须在请求 OFFBOARD 之前就已持续发布；丢失目标或障碍输入时进入安全悬停，禁止输出未初始化指令。
节点脚本放 scripts/。开发时用 mock ObstacleArray publisher 验证势场行为，不依赖其他队员的模块。接口契约见 docs/interfaces.md，本包不得修改该文件与 mission_msgs。
