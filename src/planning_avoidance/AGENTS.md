# planning_avoidance — Agent 规则

方向：避障（人工势场法）。负责人 @March621。
职责：订阅 /pointcloud/obstacles、/mission/goal、/mission/state、/mavros/state 与
/mavros/local_position/pose，用 APF 生成避障控制指令，发布 /mavros/setpoint_raw/local
（mavros_msgs/PositionTarget，≥20 Hz，PX4 OFFBOARD 要求 >2 Hz）。
本包是该 topic 的唯一发布者（契约 §2）；场地边界与静态墙体由本包参数配置（契约 §6）。
set_mode / arming / land 服务全部归 mission_control（契约 §7），本包不得调用任何 mavros 服务。
注意：setpoint 流必须在 OFFBOARD 请求前就已持续发布；位姿/状态/障碍输入超时或
ObstacleArray.valid=false（CROSS_OBSTACLES 阶段）时进入安全悬停，禁止输出未初始化指令。
/mission/goal 锁存，不因发布时间旧而失效；GATE_CROSS/RING_CROSS 等精确通过状态降速。
节点脚本放 scripts/。开发时用 mock（normal/empty/invalid/stop 四类语义）验证势场行为，
不依赖其他队员的模块；离线回归用上游布局库作测试数据（运行时不读其他包文件/常量）。
接口契约见 docs/interfaces.md，本包不得修改该文件与 mission_msgs。
实现、参数与验证程度见本包 README.md。