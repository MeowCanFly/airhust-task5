# 一页团队协作总览

## 任务与分工

任务书要求无人机从 H 标起飞，稳定悬停到 1.2 m 并保持 3 s，穿越柱区，完成穿门或穿环，识别二维码，到对应图片上方降落。地图中的柱、门、环、二维码和图片排列会随 seed 改变。当前工程选择“两道门”为主线的 `passage_mode=gate`，方环保留为备选。

| 成员 | 方向 | 一句话责任 | 关键输出 |
| --- | --- | --- | --- |
| HZ7-cat | 集成 | 决定任务阶段、目标点和飞控服务，保证各节点按接口接起来 | `/mission/goal`、`/mission/state`、MAVROS 模式/解锁/降落服务 |
| Citrate657 | 视觉 | 从下视图像中解二维码、识别三类图片、估计门环中心 | `/vision/recognitions`、`/vision/passage_targets` |
| Ivonne327 | 点云 | 从 Livox 原始回波中提取 map 系圆柱障碍 | `/pointcloud/obstacles` |
| March621 | 避障 | 根据目标、状态和障碍生成唯一、连续、可降级的控制流 | `/mavros/setpoint_raw/local` |

## 一张图看边界

```text
 /livox/lidar ──> perception_pointcloud ──> /pointcloud/obstacles ─┐
                                                                     │
 /usb_cam/image_raw ─┐                                               ▼
 /usb_cam/camera_info├─> perception_vision ──> /vision/* ──> mission_control
 /mavros/local_position/pose ┘                                  │      │
                                                                │      └─> MAVROS 服务
                                             /mission/goal ─────┤
                                             /mission/state ────┤
                                                                ▼
 /mavros/local_position/pose ─────────────> planning_avoidance
 /pointcloud/obstacles ───────────────────>        │
                                                    └─> /mavros/setpoint_raw/local
                                                               （唯一发布者）
```

关键边界：

- 视觉和点云只报告“看到了什么”，不决定任务阶段，不发 setpoint。
- mission_control 只决定“现在做什么、飞到哪里、何时调服务”，不发布 setpoint。
- planning_avoidance 只执行目标和安全控制，不修改任务状态，不调用 MAVROS 服务。
- Gazebo world 真值、`/gazebo/model_states` 和 `/mission/qr_text` 只能用于离线断言，不能进入最终控制链。

## 四条协作规则

1. **时间以消息时间为准。** 位姿、点云、图像、识别结果都有时效；`latch=true` 只保证新订阅者收到最后一条，不代表数据新鲜。
2. **失败要显式。** 点云输入失效发 `valid=false`；视觉无结果发空数组；任务控制进入 `SAFE_HOLD`；避障持续发保持 setpoint，不能停流。
3. **状态决定控制模式。** `CROSS_OBSTACLES` 强制要求新鲜有效障碍；`GATE_ALIGN/GATE_CROSS` 使用低速和航向约束；`SAFE_HOLD/ABORT/DONE/LAND` 由避障保持位置，飞控服务仍由 mission_control 管理。
4. **感知不可信时不靠历史位姿硬穿。** `visible=false` 只能代表历史估计，必须等待新鲜可见结果；这与“失败时可恢复”并不矛盾，恢复也必须以新鲜输入为前提。

## 评分与完成状态

任务书正文写“满分 180 分”，但分项是起飞 30、避障 50、穿门或穿环 60、二维码 10、降落 40，直接相加为 190；两项都完成又记为 120。官方总分口径没有被本仓库确认，答辩时应引用单项验收，不自行修正比赛总分。

| 验收项 | 当前证据 | 状态 |
| --- | --- | --- |
| 起飞与 3 s 悬停 | seed 42、7、2026 最终候选均进入并离开 `HOVER_3S` | 三 seed 通过 |
| 穿柱区 | 三 seed 均越过 map `x=6.5`；真值复核柱体最小净空 0.597/0.703/0.677 m | 3/3 通过 |
| 两道门 | 三 seed 均完成两轮 `GATE_ALIGN/GATE_CROSS` | 3/3 通过 |
| 二维码 | 三 seed 分别识别 `doubao`、`qianwen`、`pangu` | 三类随机内容均整机通过 |
| 正确图片降落 | 三轮落到对应图片，误差 0.145/0.221/0.117 m | 3/3 通过 |
| 门加环双项 | `RETURN_CORRIDOR` 保留但明确禁用 | 未实现验收 |
| 多 seed | 最终候选 `cdda418` 的 42、7、2026 均到 `DONE` | 3/3 通过 |
| 干净克隆复现 | 构建、全量测试和最短启动命令已整理并执行 | 通过 |

## 现场演示编排

1. **总览 40 s：** 展示上面的数据流，指出 `/mavros/setpoint_raw/local` 只有一个发布者。
2. **快速可重复演示 2 min：** 运行 mission 纯状态机测试和避障 `selfcheck`，屏幕上同时出现 `PASS`、状态名和 setpoint 速率。
3. **主证据 90 s：** 展示三 seed 的 LAYOUT、完整状态序列、二维码、落点误差和几何碰撞复核。
4. **分模块讲解 5 min：** 每人只讲自己的输入、核心函数、一个失败案例和对应证据。
5. **主动收口 40 s：** 明确三 seed 3/3、双项未启用和解释几何碰撞复核口径；给出六个证据量：seed、状态序列、原始 Livox、`ObstacleArray`、setpoint、碰撞/落点真值。

如果现场 VM 被占用或 Gazebo 负载过高，使用已录状态日志和 rosbag 回放，不以重新启动第二个 Gazebo 作为默认方案。

## 交叉提问口径

- 问“为什么 seed 42 通过仍不能算完成”：因为任务书明确会重新随机布局，中央验收要求能适应不同柱、门和图片排列，单 seed 只能证明一条路径可闭环。
- 问“为什么有完整主线和门环识别，仍说双项没做”：完整主线只选穿门。双项需要 `RETURN_CORRIDOR` 返回过渡区、切换到另一项并保持两套评分证据，代码目前主动拒绝开启。
- 问“哪个模块最容易拖垮系统”：视觉门环近平面可见性和点云近柱回波，因为它们会把“控制的输入”变成空或不可信；控制侧的职责是安全降级，不能凭空补出障碍或门位姿。
- 问“团队合作体现在哪里”：体现在统一的 `map` 坐标、消息时间、`valid/visible/空数组` 语义、唯一 setpoint 所有者和状态边界；不是简单把四个脚本同时 launch。
