# 避障答辩摘要

> 完整零基础代码手册：[planning_avoidance 答辩与代码讲解手册](../../src/planning_avoidance/docs/DEFENSE_AND_CODE_GUIDE.md)
>
> 历史验收材料：[FINAL_REPORT.md](../../src/planning_avoidance/docs/FINAL_REPORT.md)

## 1. 30 秒开场

> 我负责把任务目标、任务状态、无人机位姿和点云障碍变成唯一、连续、可降级的 setpoint 流。普通航段使用人工势场和切向绕行，近距离有独立限速和硬安全层；任务进入 SAFE_HOLD 时冻结预测锚点并持续保持。规划节点不决定任务，也不调用模式、解锁或降落服务。

## 2. 模块边界

### 输入

| Topic | 用途 |
| --- | --- |
| `/mission/goal` | 当前目标点 |
| `/mission/state` | 当前任务阶段 |
| `/pointcloud/obstacles` | 柱体列表与 valid |
| `/mavros/local_position/pose` | 当前 map 位姿和速度估计 |
| `/mavros/state` | FCU 连接状态 |

### 输出

```text
/mavros/setpoint_raw/local
```

这是生产系统中的唯一 setpoint 发布者。

### 不负责

- 不识别门、二维码、图片或点云；
- 不决定任务状态；
- 不调用 OFFBOARD、arming、land Service；
- 不订阅 Gazebo 真值。

## 3. 30 Hz 主循环

```text
_on_timer
 -> 无位姿：不发布
 -> 位姿超时：保持
 -> mission state 缺失/超时：保持
 -> SAFE_HOLD/ABORT/DONE/LAND/未知：保持
 -> FCU 断连：保持
 -> 无 goal：保持
 -> 筛选有效障碍
 -> ApfController.step()
 -> 到点/扫描/冻结航向处理
 -> 当前位置 + 速度 × 0.35 s
 -> 边界/高度夹取
 -> 选择 yaw
 -> 发布 PositionTarget
```

**安全优先级高于 APF。** 输入不可信时不能继续执行普通路径规划。

## 4. 为什么是 `pos + v × lead_time`

只发当前位置会让位置 setpoint 与前馈速度不一致。`lead_time=0.35 s` 给位置控制器一个与速度方向一致的前视点。

它不是预测无人机真实到达点，也不跨越任务 goal。

## 5. APF 的通俗解释

### 引力

```text
F_att = min(k_att * d, att_max) * 指向目标单位向量
```

目标远远吸引飞机，但速度/力幅有上限。

### 柱斥力

```text
d_surface = 柱心距 - radius
```

越靠近表面，推力越大；超出影响半径 `rho0` 后为零。

### 为什么仅靠 APF 不够

会出三类问题：

1. 正对柱子时引力/斥力对冲，原地卡住；
2. goal 在障碍附近时，永远到不了；
3. 单帧漏检或控制时断时续时，仍可能撞上。

## 6. 四项关键增强

### GNRON 目标邻近处理

目标靠近柱子或墙时，斥力按目标到障碍的距离衰减。否则目标被障碍“包住”，无人机永远停在外面。

### 切向绕行与逃逸

切向项把运动方向转到柱面的切线，选择左右绕行。长时间没有缩短目标距离时，代码翻转切向、提高逃逸增益、短暂降低斥力。

### 近距硬安全层

平滑势场不是最后一道保险。避障在很近的表面距离下分级限速，并在更近时禁止朝柱速度：

- `0.65 m` 附近进入慢速包络；
- `0.10 m` 附近禁止继续朝柱；
- `<0.15 m` 零水平速度。

### 短时漏检记忆

`CROSS_OBSTACLES` 中，如果刚有近邻、随后出现短暂有效空列表，可在 0.35 s 内沿用最近的障碍位置。过期、`valid=false` 或其他状态都不能无限沿用。

## 7. 门环阶段的航向

### ALIGN 有界扫描

到观测点后，避障可做 ±60°、20°/s 的 yaw 扫描，让下视相机把不同门角带入画内。

扫描停止条件：

- goal 换点；
- 任务状态变化；
- 到 CROSS；
- mission state 失效；
- 安全保持。

### CROSS 固定航向

`GATE_CROSS` 不做扫描，保持精确穿越航向。任务是低频 goal，避障是 30 Hz 连续控制。

## 8. SAFE_HOLD 预测锚定与 episode 闩锁

只用当前位姿作锚点时，飞机可能仍以很大速度过冲。节点从相邻位姿差分得到低通速度，在进入 SAFE_HOLD 时预测一个短暂前视停止点。

门区 SAFE_HOLD 可能反复进入。若每次闪断都换新锚点，会逐渐累积漂移。修复 #109/#112：

- 预测锚点；
- 同一 goal/门 episode 保持锚点闩锁；
- mission_control 重发同一 goal 时仍能识别为同一 episode。

最终证据：

- seed 2026 SAFE_HOLD 振荡段由 11 降至 1；
- 单段漂移由 0.753 m 降至 0.177 m。

恢复继续飞仍由任务层的 2 s blocker 去抖决定；避障只负责稳定保持。

## 9. 代码入口

| 文件/对象 | 先看什么 |
| --- | --- |
| `scripts/apf_core.py` | `ApfParams`、`ApfController.step()`、引力/斥力/切向/近距安全 |
| `scripts/avoidance_node.py` | 五个回调、`_on_timer()`、状态安全门、锚点、yaw、PositionTarget |
| `scripts/selfcheck.py` | 不启动 Gazebo 的 ROS 健康检查 |
| `scripts/mock_inputs.py` | normal/empty/invalid/stop |
| `launch/avoidance.launch` | 参数和 topic wiring |
| `tests/` | 算法、节点、自检、100 布局 × 5 航线 |

完整公式和参数见包内手册。

## 10. 测试与证据

### 当前模块

- APF 核心：44/44；
- 节点桩：72/72；
- selfcheck：26/26；
- 布局回归：100 × 5 = 500/500；
- 文档 PR #118 CI 通过；
- 最终候选的设计输入验证来自整机 42/7/2026。

### 真实 setpoint

- 某链路 pillar_4 理论/实际速度 0.520 m/s；
- 有原始回波时，点云 + 避障近距链路速度 0.800 -> 0.150755 m/s；
- seed 2026 恢复振荡与漂移改善见上节。

### 仍然 open 的 #47/#80

#47：

- SAFE_HOLD 振荡明显改善；
- 门区整机在最终三 seed 完成；
- 但受控固定高度、固定偏航和全部注入失锁专项没有穷尽。

#80：

- 有回波时近距硬制动成立；
- 原始零回波时感知没有输入，避障不能生成障碍；
- 任务采用 2 m 柱区高航线和 SAFE_HOLD 兜底；
- 不宣称真实最近柱零回波下的硬制动已闭环。

## 11. 十个答辩问答

### 1. 为什么由你们独占 setpoint？

> 多个节点同时发控制会让 PX4 收到矛盾目标。唯一发布者把安全优先级、状态和障碍处理集中到一条链。

### 2. APF 的吸引和排斥怎么算？

> 目标产生截断的线性引力；柱面距离小于影响半径时产生反向斥力，越近越强。

### 3. 为什么正对柱子会卡住？

> 引力和斥力共线对冲。切向项让飞机沿柱面绕行，必要时翻转方向并增强逃逸。

### 4. 为什么不删除斥力解决卡死？

> 删除会破坏安全。GNRON 只在目标接近障碍时衰减，同时保留独立近距硬层。

### 5. 为什么发位置和速度？

> 位置给位置控制器目标，速度提供方向前馈。forward `lead_time` 让二者一致，但仍受 goal 和场地边界约束。

### 6. `SAFE_HOLD` 为什么不只发当前位置？

> 当前位姿可能正高速过冲。预测锚点提前考虑短暂停止距离，episode 闩锁防止反复重入不断走锚。

### 7. 如何避免感知断一帧就停整机？

> 只在 CROSS_OBSTACLES 的近邻场景做 0.35 s 记忆；接受到有效更新或到期后恢复，不能永久使用历史。

### 8. 为什么 GATE_ALIGN 会转向，GATE_CROSS 不转？

> 观测点允许有界扫描扩大门角可见性；精确穿越需要稳定航向，扫描会破坏横向控制。

### 9. 最接近柱体时一定能刹住吗？

> 有原始回波时可以；若 Livox 在该姿态零回波，避障收不到障碍，系统靠高航线和任务/输入失效兜底。我们明确保留这一边界。

### 10. 三 seed PASS 是否证明所有避障实验完成？

> 不证明。它证明基础主线和三项 random 布局完成；#47 的受控注入、固定高度/偏航和 #80 的零回波联合专项仍需更多数据。

## 12. 现场低风险演示

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 src/planning_avoidance/tests/test_apf_core.py
python3 src/planning_avoidance/tests/test_avoidance_node.py
python3 src/planning_avoidance/tests/test_selfcheck.py
python3 src/planning_avoidance/tests/test_layout_regression.py
```

ROS 自检按包内手册执行，不启动第二个 Gazebo。

## 13. 必须记住

1. 规划是唯一 setpoint 发布者。
2. APF 只是普通路径，近距硬安全层独立存在。
3. 0.35 s 记忆只用于 CROSS_OBSTACLES 近邻。
4. ALIGN 有界扫描，CROSS 冻结航向。
5. SAFE_HOLD 预测锚定 + episode 闩锁，任务恢复仍按 2 s 去抖。
6. 有回波时近距降速成立；零回波时避障没有障碍输入。
