# 第五关第一次中期报告

截至 2026-12-01（香港时间），状态基线为 main 的 `366cf5c`，当时没有开放 PR。总负责人为 Citrate657，集成负责人为 HZ7-cat。

视觉和避障已合入，点云分支已通过真实仿真数据回放，Livox 消息编译依赖已由 #34 合入。下一次共同验收是让最小状态机在标准 VM 中接通真实避障节点和 mock 感知，跑通起飞、悬停、障碍区航点与故障悬停。完整任务闭环仍待验收。

## 各方向进度

| 方向与负责人 | 已交付和验证 | 下一次交付 |
| --- | --- | --- |
| 视觉 · Citrate657 | 二维码、YOLO26n ONNX 三分类和门环中心已合入。seed 42、3、6 静态采样中，两道门可见 154/154 次，最大水平误差 2.9 cm。方环可见 60/65 次，最大水平误差 3.8 cm。seed 42 使用实时 MAVROS 位姿和预设采样点时，第一道门前 0.28–0.83 m 可见 28/28 次，距门平面不超过 0.12 m 的样本为 0/22 次。 | 和集成组核对门前对齐、近门失锁及恢复行为。首轮以穿门为主，方环作为备选。 [#13](https://github.com/MeowCanFly/airhust-task5/issues/13) |
| 点云 · Ivonne327 | 功能分支 `feat/perception_pointcloud-obstacle-extraction` 仍在 `c5e6e0a`。Noetic VM 中回放 seed 42 的 151 帧 Livox 数据和配套 MAVROS 位姿，166 条障碍列表中 152 条有效，输出为 map 系。保持位姿和仿真时钟更新并停发点云，超过 0.4 s 后的 11 条输出均无效。样本来自出生点，观察到疑似重复柱子。 | 用公开 bag 复核同柱分簇，更新 main 后开 PR。后续在障碍区测召回、重复检出和中心误差。 [#8](https://github.com/MeowCanFly/airhust-task5/issues/8) |
| 避障 · March621 | APF、mock 输入和安全 setpoint 已由 #36 合入。修复后统一向 MAVROS 发布 ENU，隔墙按 Gazebo 碰撞盒对齐。CI 通过，离线 500/500 条路线通过。 | 与集成组核对真实 MAVROS 回显、输出频率、断流悬停和 SITL 穿越。 [#36](https://github.com/MeowCanFly/airhust-task5/pull/36) |
| 集成 · HZ7-cat | #35 已合入 M2 仿真与数据基线。seed 42 的独立点云 bag 已公开发布。main 上的 bringup 仍是地图启动和节点接线骨架。 | 用 mock 感知接通最小状态机，在 #11 给出可运行分支、启动命令和日志，再开展至少三个 seed 的整机验收。 [#11](https://github.com/MeowCanFly/airhust-task5/issues/11) · [#12](https://github.com/MeowCanFly/airhust-task5/issues/12) |

视觉指标的静态采样使用 Gazebo 图像和测试位姿。实时 MAVROS 采样的飞行由预设点驱动。避障的 500 条路线是离线回归。整机飞行、碰撞和闭环指标以 VM 联调日志为准。[视觉验证记录](../src/perception_vision/README.md) · [避障验证记录](../src/planning_avoidance/README.md) · [main CI](https://github.com/MeowCanFly/airhust-task5/actions/runs/46644047836)

## 首轮 VM 联调

1. **核对 MAVROS 链路。** 在 Ubuntu 20.04 / ROS Noetic + PX4 SITL + Gazebo Classic 环境接入避障包的 `avoidance.launch`。确认 `/mavros/setpoint_raw/local` 只有避障节点一个发布者，频率至少 20 Hz。核对 `/mavros/setpoint_raw/target_local` 的方向与高度，按接口规定确认反馈流稳定后再请求 `OFFBOARD`。
2. **用 seed 42 跑最小状态机。** 先用 mock 障碍列表跑起飞、悬停 3 秒和障碍区航点。在 `CROSS_OBSTACLES` 注入 `valid=false`，记录进入 `SAFE_HOLD` 的状态变化，并确认避障节点持续发布悬停指令。另测有效空列表和停发超时。
3. **逐项替换真实输入。** 点云接入时使用包内 `pointcloud.launch` 和默认 YAML，视觉使用 `passage.launch` 复测门前对齐。贴近门平面失去可靠观测时，按 v1 暂停通过。集成组记录每个 seed 的状态序列、碰撞次数、失败原因和复现命令。

标准接口以 [interfaces.md](interfaces.md) 为准。状态机负责目标、模式、解锁和降落，避障节点独占 setpoint 发布。首轮联调入口及各方向回复集中在 [#11](https://github.com/MeowCanFly/airhust-task5/issues/11#issuecomment-7305206967)。

## 仿真数据与复现

- 点云回放样本为 seed42-livox.bag，15.0 s 仿真时间，LZ4 约 51 MB，包含 151 帧 laser_livox 点云、MAVROS 位姿、IMU 和 TF。SHA-256 为 abd420617e4abf94b9cdbf1700eab387aee3b39226c955a63f590ad05aafa99e。 [GitHub 下载](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-livox.bag) · [点云回放数据](https://github.com/MeowCanFly/airhust-task5/issues/9#issuecomment-7305290301)
- Gazebo 默认启动时，/livox/lidar 可能只有发布者注册。持续订阅 Gazebo 原生 laser_livox/scan 可临时唤起 ROS 出帧。SSH 下若相机话题缺失，可在有可用 X11 会话的 VM 设置 `DISPLAY=:0` 后启动 Gazebo。完整步骤、各 bag 的录制范围和坐标换算见 [M2 基线](m2-baseline.md)。

## 队员与 Agent 交接

从当前 main 开工作分支，先读根目录和目标包的 `AGENTS.md`，再核对对应 Issue 的最新留言。每次交接在原 Issue 写清提交或 PR、实际验证、可运行命令和阻塞。涉及多个方向的联调结果在 #11 汇总。记录验收时同时附上代码提交、seed、输入是 mock、bag 还是实时仿真，以及失败日志位置。
