# 状态机阅读指南

需要从 ROS 零基础开始学习、按真实函数准备答辩时，先读
[defense-guide.md](defense-guide.md)。本文件只提供最短代码阅读路线。

## 先理解两个文件

`scripts/mission_node.py` 是 ROS 翻译层：收 ROS 消息、调用 MAVROS 服务、发布 goal/state。
它不负责决定下一步任务。

`scripts/mission_state_machine.py` 是任务决策层：根据输入决定“保持当前状态、换目标、
切换状态还是安全终止”。它不导入 rospy，所以可以脱离 Gazebo 做单元测试。

## 只按这个顺序读

1. `States`：确认系统只有契约规定的 16 个状态。
2. `MissionStateMachine.update()`：每次循环的唯一入口。
3. `_transition()`：所有状态切换的统一出口。
4. `_update_takeoff()`、`_update_hover()` 等：阅读具体状态如何工作。
5. `_flight_precheck()`、`_update_safe_hold()`：最后阅读公共异常处理。

不要从所有 dataclass 和参数开始背。它们只是输入、输出和配置的数据容器。

## 一次循环发生什么

```text
ROS 回调收到消息
        |
        v
add_pose / add_recognitions / ... 只保存输入
        |
        v
update(now)
  1. _begin_tick              接收本周期输入，检查 ROS 时间
  2. _check_global_failures   检查 map 跳变和服务连续失败
  3. _flight_precheck         检查 FCU、位姿、setpoint
  4. _dispatch_active_state   执行当前状态对应的 handler
        |
        v
状态 handler 决定保持、更新 goal 或调用 _transition()
        |
        v
mission_node.py 发布变化后的 goal/state，并执行服务请求
```

因此，看懂一个状态只需回答三个问题：它在等待什么？它把目标放在哪里？
满足什么条件后离开？

## 默认主线速查

| 当前状态 | 等待或执行什么 | 离开后 |
| --- | --- | --- |
| INIT | FCU 连接、有效 map 位姿、连续 1 秒 setpoint；请求并确认 OFFBOARD | TAKEOFF |
| TAKEOFF | 解锁，到达 `(0,0,1.2)` | HOVER_3S |
| HOVER_3S | 在容差内累计悬停 3 秒 | CROSS_OBSTACLES |
| CROSS_OBSTACLES | 障碍输入有效，先在 `x=0.5` 爬升到 2.0 m，再前进到 map `x=6.5` | GATE_ALIGN |
| GATE_ALIGN | 动态观测点/六点搜索；完整 XYZ 与 3 个不同 image stamp 后锁存；稳定途中 hint 仍须重新到点 | GATE_CROSS |
| GATE_CROSS | 使用对齐时锁存的中心，沿 map `+x` 到穿越点；近平面失锁不更新位置 | 第二道 GATE_ALIGN 或 QR_INSPECT |
| QR_INSPECT | 在二维码上方，同一 QR 标签连续三个不同图像周期 | PAD_SEARCH |
| PAD_SEARCH | 依次搜索三个候选点，只接受候选区内的 `pad:<QR类别>` | PAD_APPROACH |
| PAD_APPROACH | 对准候选区内的匹配图片，最新一周期仍有未超时的匹配结果 | LAND |
| LAND | 调用降落服务，接地高度持续稳定 | DONE |
| DONE | 任务完成，不再推进 | 无 |

`passage_mode=ring` 时，两道门流程替换为单个 `RING_ALIGN -> RING_CROSS`。
`RETURN_CORRIDOR` 仅保留名称，第一版不启用。

## 异常主线速查

| 情况 | 代码行为 |
| --- | --- |
| 位姿、FCU 状态或 setpoint 超时 | `_flight_precheck()` 进入 SAFE_HOLD 或按严重度 ABORT |
| 穿柱时障碍输入无效/超时 | `_update_cross_obstacles()` 进入 SAFE_HOLD |
| ALIGN 当前门环尚未提交 | 允许固定几何航点搜索；视觉流无效或搜索耗尽则 SAFE_HOLD |
| ALIGN 已提交门中心 | 不再要求持续可见；视觉流仍须有效，门前对齐到点后进入 CROSS |
| CROSS 当前门环不可见 | 不更新锁存中心；视觉流仍新鲜时继续有界穿越 |
| CROSS 横向/高度离窗 | 丢弃旧穿越路径并进入 `SAFE_HOLD`；恢复后回 `GATE_ALIGN` 重搜索 |
| QR/PAD 识别输入超时 | `_recognition_stream_usable()` 进入 SAFE_HOLD |
| 空识别数组 | 属于有效输入；QR 重新计数，PAD_SEARCH 继续搜索 |
| 同名图片出现在候选区外 | `_pad_item_in_candidate_area()` 拒绝该结果，不更新目标或触发降落 |
| SAFE_HOLD 输入恢复 | `_recovery_blockers()` 全部连续清除 2 s 后回到原状态或重对齐 |
| 持续不可恢复 | 超过 `safe_hold_abort_timeout` 后进入 ABORT |
| FCU 断连、map 跳变、服务连续失败 | 进入 ABORT，并在仍可能时请求降落 |

关键原则：SAFE_HOLD 的目标是当前位置，不是原来的穿越点。恢复时必须重新拿到
当前有效输入，不能拿历史门环或图片位姿继续飞。

越窗重对齐是专用路径：passage 流仍须新鲜 valid，但只要流正常，数组可以为空；
状态机回到 `GATE_ALIGN` 重新执行观测点和六点搜索。普通 SAFE_HOLD 仍要求当前
可见目标，不能把空数组恢复放宽到其他阶段。

## 三个最容易混淆的名字

| 名字 | 含义 |
| --- | --- |
| `stamp` | 数据本身的 ROS 时间，例如图像时间；用于判断数据是否过期 |
| `received` | 本节点收到数据的 ROS 时间；用于判断 FCU/setpoint 流是否仍在更新 |
| `state_version` / `goal_version` | 状态或目标变化的计数器；ROS 层据此决定何时发布 |

`latch=true` 是 ROS Publisher 的行为：新订阅者仍能收到该 Publisher 最后一条消息。
它与识别结果是否过期无关，状态机仍要检查 `stamp`。

## 用测试帮助阅读

`test/test_state_machine.py` 中的 `test_nominal_gate_mainline()` 给出了一条完整正常流程。
其余测试用名字直接对应异常场景，例如 QR 不连续、门环失锁、位姿超时和 ABORT。
修改状态逻辑后运行：

```bash
python3 src/mission_control/test/test_state_machine.py
python3 src/mission_control/test/test_evaluation_contract.py
```
