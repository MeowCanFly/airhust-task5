# 第五关第二次中期报告

**截至 2026 年 12 月 2 日 17:50（香港时间），项目工程完成度估算为 62%。真实感知整机主线已有验收记录的 seed 为 0/3，下一目标是让 seed 42 从起飞跑到正确图片降落。**

主分支快照为 `53cfbb4`，GitHub CI 已通过。集成分支 `feat/mission_control-live-integration` 的 `8e2d4f3` 已把真实点云、视觉、避障和状态机接入同一个启动文件。主分支的 `bringup.launch` 此时仍是地图和接线骨架。[主分支快照](https://github.com/MeowCanFly/airhust-task5/commit/53cfbb4) · [主分支 CI](https://github.com/MeowCanFly/airhust-task5/actions/runs/46816941706) · [联调分支快照](https://github.com/MeowCanFly/airhust-task5/commit/8e2d4f3) · [第一次中期报告](midterm-report-1.md)

## 完成度口径

按本次报告设定的交付权重计分，四组分项为已确认进度除以该项权重，四舍五入取整数。分项证据可来自主分支或已发布的工作分支。整机验收单独计分，只有实时 SITL 飞行日志才计入。62% 是工程进度估算，赛事得分按任务书另行计算。默认主线为依次穿两道门，方环保留为备选，双项加分在主线稳定后安排。[任务拆解与既定里程碑](task-breakdown.md) · [接口契约 v1](interfaces.md)

| 交付项 | 权重 | 已取得 | 当前完成度 | 计分依据与剩余验收 |
| --- | ---: | ---: | ---: | --- |
| 项目基础与共享接口 | 10 | 10 | 100% | 可复现场景、v1 消息与接口、主分支 CI 基础已具备。传感器实时出帧与飞行数据归相关组验收。 |
| 视觉 · Citrate657 | 25 | 19 | 76% | QR、三类图片模型、门环中心和分项验证已有证据。剩近门实时稳定性、独立布局及无目标负例回归。 |
| 点云 · Ivonne327 | 15 | 11 | 73% | 提取节点、失效语义、mock 和静态 bag/Gazebo 验证已交付。剩移动场景和可复现的持续出帧。 |
| 避障 · March621 | 15 | 12 | 80% | APF、限速、安全 setpoint、离线路线和 ROS 自检已验证。剩真实 MAVROS 回显、飞行绕障与停障恢复。 |
| 任务控制与接线 · HZ7-cat | 15 | 10 | 67% | 状态机、ROS mock 和联调分支接线已交付。剩标准 VM 的真实飞控、异常和降落验证及合入。 |
| 整机验收 · HZ7-cat 统筹 | 20 | 0 | 0% | seed 42 完整主线 8 分，3 个 seed 全部通过再加 5 分，扩至 10 个 seed 再加 5 分，干净克隆一键启动与交付复现再加 2 分。 |
| **合计** | **100** | **62** | **62%** | **实时整机主线已记录 0/3。** |

## 第一次报告之后的进展

- **视觉。** #42 已合入。1.2 m 高度下，三个 seed 的预设采样中，门检测有效帧从 40/491 提升至 209/491。门平面前后 ±18 cm 内从 3/78 提升至 18/78。12 月 2 日的候选版在 seed 42 最新一轮实时对照中，第二道门为 6/13，最长连续漏检帧首尾跨度 1.2 s。同批图像上的离线新判定达到 13/13，最大纵向误差由 2 cm 增至 8 cm，候选版仍待独立样本和实时节点验收。[#42](https://github.com/MeowCanFly/airhust-task5/pull/42) · [实时对照](https://github.com/MeowCanFly/airhust-task5/issues/13#issuecomment-7341377872) · [离线复测](https://github.com/MeowCanFly/airhust-task5/issues/13#issuecomment-7341466111)
- **点云。** #41 已合入，点云包 21 项测试通过。同柱重复在两种静态样本中均为 0。seed 42 公共 bag 和出生点实时 Gazebo 的可见实例召回分别为 82.6% 和 60.5%，输出约 10 Hz。实时测试依赖仓库外 Livox 模型覆盖。该次 VM 的全工作区测试有两项视觉 QR 等待超时，后续整机环境需复跑确认。[#41](https://github.com/MeowCanFly/airhust-task5/pull/41) · [M2 基线](m2-baseline.md)
- **避障。** 500/500 条离线路线通过。标准 VM 用合成输入经真实 ROS 话题跑通 6 项自检，活动指令实测 30 Hz，失效和超时场景均观测到零速度，穿门阶段低速上限实测 0.300 m/s。下一步核对 PX4 SITL 的回显和真实绕障轨迹。[标准 VM 自检](https://github.com/MeowCanFly/airhust-task5/issues/11#issuecomment-7314835308) · [避障包](../src/planning_avoidance/README.md)
- **集成。** Linux VM 的状态机测试 24/24 通过，ROS mock 的正常用例到达 `DONE`，空结果、断流和无效输入的异常用例记录了 `SAFE_HOLD` 与 `ABORT`。联调分支已接线，仍需用真实 FCU、感知和飞行动力学逐段确认。状态机在门不可见时按 v1 悬停，第二道门失锁会直接影响主线。[状态机验证记录](https://github.com/MeowCanFly/airhust-task5/blob/8e2d4f3/src/mission_control/docs/validation.md) · [#11 联调](https://github.com/MeowCanFly/airhust-task5/issues/11) · [#12 多 seed 验收](https://github.com/MeowCanFly/airhust-task5/issues/12)

## 各组加速计划

| 组别 | 12 月 2 日当晚并行交付 | 12 月 3 日联调交付与验收 |
| --- | --- | --- |
| 集成 · HZ7-cat | 固定联调提交与环境，执行 `catkin_make`。用 `roslaunch mission_control bringup.launch seed:=42 gui:=false` 开一轮整机预检，核对节点、图像、LiDAR、MAVROS 位姿和 setpoint 回显。保存首个失败状态及前后日志。 | 负责单台 Gazebo 的飞行排程。先分段验证 OFFBOARD、解锁、1.2 m 悬停 3 s、绕障、两道门、QR 与降落，再跑 seed 42 完整主线。整理可复现命令与整机日志，按 #11 提交接线改动，并在 #12 登记通过的 seed。 |
| 视觉 · Citrate657 | 对同一批图像和位姿复测线上节点与候选版，分别统计低评分、回调截断和实际掉帧。优先处理第二道门；用 seed 7、2026 或其他独立布局，以及空画面、遮挡、输入断流做负例。 | 在 5 Hz 发布目标下复验两门 ID、中心误差、最长连续漏检和消息间隔。将测试结果交给集成组，使用新鲜可见目标检验两门都能通过。并行复跑 QR 超时用例，核对三个 QR 类别、匹配图片和 LAND 前的最新识别。 |
| 点云 · Ivonne327 | 与集成确认 headless 下 Livox 持续出帧的已验证环境配置，记录启用方法与输入、输出频率；与避障组共同确认有效空帧与 `valid=false` 的处理。 | 从 seed 42 移动飞行录制一段柱区 bag，记录可见柱召回、P95 中心误差、重复检出、最久断流时长。带真实点云验证过柱区，再做停发和恢复，提供最小复现与日志。 |
| 避障 · March621 | 复跑 `roslaunch planning_avoidance selfcheck.launch`。与集成确认 `/mavros/setpoint_raw/local` 唯一发布者、频率 ≥20 Hz，以及 OFFBOARD 前回显连续至少 1 s、坐标方向一致。 | 用真实点云验证从柱区入口飞到 `map x > 6.5`，记录碰撞、最近障碍距离、最大横向偏差和卡滞位置。注入无效障碍或断流，核验减速/悬停与恢复；跟视觉组联合记录门前对齐和通过速度。 |

**今天并行做分项复测，整机窗口由集成组统一排程。** 如果 seed 42 卡在近门，各组当天继续验证可独立执行的绕障和 QR/降落片段，用同一份故障日志推进复测。完整主线通过以同一架次的连续记录为准。当前契约要求门不可见时进入 `SAFE_HOLD`，恢复须收到新鲜有效观测。每组在对应 issue 交接提交号、命令、输入类型、首个失败点、日志和下一步。[联调交接 #11](https://github.com/MeowCanFly/airhust-task5/issues/11) · [点云数据 #9](https://github.com/MeowCanFly/airhust-task5/issues/9) · [近门复测 #13](https://github.com/MeowCanFly/airhust-task5/issues/13)

## 冲刺里程碑

| 香港时间 | 目标 | 放行条件 |
| --- | --- | --- |
| 12 月 2 日晚 | seed 42 开飞条件齐备 | 真实节点齐全，Livox 与相机持续出帧，MAVROS 回显和唯一 setpoint 链核对完成。若未达标，记录首个阻断、处理人和复测窗口。 |
| 12 月 3 日 | 首个完整主线并扩到 3 个 seed | seed 42 先从 `INIT` 到 `DONE`，再跑 seed 7 和 2026，覆盖三种二维码内容及不同门型。每次核对悬停、避障区越界、两道门、碰撞次数、正确解码、目标图片与接地位置。 |
| 12 月 4 日 | 扩至至少 10 个不同 seed | 串行运行，记录通过数、失败阶段与碰撞，补做点云断流、门失锁和识别断流。修复后先复测原失败 seed，再补跑回归。 |
| 12 月 5 日 | 主线冻结与交付复现 | 用干净克隆完成 `catkin_make` 与一键启动，固定演示提交、启动参数和日志。双项加分仅在主线达到多 seed 验收后评估。 |
| 12 月 6 日 | 提交仓库与答辩准备 | 优先处理阻断，确认仓库与演示可复现。答辩时段以组织者通知为准。 |

整机通过记录至少包含提交号、seed 和 `LAYOUT`、飞行状态序列、完成阶段、碰撞次数、实际解码、预期与实际降落图片、落点以及日志位置。布局和二维码真值仅用于离线判定。[多 seed 验收 #12](https://github.com/MeowCanFly/airhust-task5/issues/12)
