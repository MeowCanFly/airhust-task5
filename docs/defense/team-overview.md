# 一页团队协作总览

## 1. 任务一句话

无人机从 H 标起飞，在 1.2 m 高度稳定悬停 3 秒，穿过随机柱区，完成门或环，识别二维码，再找到与二维码类别对应的地面图片并降落。

本队当前选择的基础主线是：

```text
起飞 -> 悬停 -> 柱区
     -> 第一门 -> 第二门
     -> QR -> 对应图片 -> LAND -> DONE
```

## 2. 四人各自负责什么

| 成员 | 方向 | 通俗职责 | 主要输出 | 不负责 |
| --- | --- | --- | --- | --- |
| @HZ7-cat | 集成 | 决定任务阶段、目标和飞控动作，保证各节点接起来 | `/mission/goal`、`/mission/state`、MAVROS 服务 | 不识别、不发 setpoint、不读真值 |
| @Citrate657 | 视觉 | 从下视图像识别门、二维码和图片，换算到 map | `/vision/passage_targets`、`/vision/recognitions` | 不决定任务状态、不控飞机 |
| @Ivonne327 | 点云 | 从 Livox 回波中提取柱体障碍并表达数据是否可信 | `/pointcloud/obstacles` | 不规划、不控飞机、不补造不存在回波 |
| @March621 | 避障 | 把目标、障碍、状态和位姿变成连续安全控制 | `/mavros/setpoint_raw/local` | 不改变任务语义、不识别、不调模式/降落 Service |

## 3. 一张图看数据流

```text
                          感知层
/livox/lidar ----> pointcloud ------> /pointcloud/obstacles ----┐
                                                                │
/usb_cam/image_raw ┐                                            │
/usb_cam/camera_info├-> vision ------> /vision/passage_targets -┤
/mavros/.../pose   ┘                  /vision/recognitions -----┤
                                                                v
                                                         mission_control
                                                         │            │
                                  /mission/goal ---------┤            └-> MAVROS 模式/解锁/降落 Service
                                  /mission/state --------┤
                                                         v
                                                planning_avoidance
                                                         │
                                                         └-> /mavros/setpoint_raw/local
                                                                  │
                                                                  v
                                                             PX4 -> Gazebo
```

只记四句：

1. 感知负责“看见什么”；
2. 任务状态机负责“下一步做什么”；
3. 避障负责“怎样安全地飞”；
4. PX4 负责执行。

## 4. 五条协作规则

### 规则一：所有控制位置使用 `map`

视觉、点云、goal 和避障都以 `map` 为共同飞行坐标。Gazebo world 只用于离线判卷。

### 规则二：时间以消息 `stamp` 为准

latch 只让后来订阅者收到最后一条，不代表消息新鲜。数据超时就不能继续推进。

### 规则三：有效空结果与无效输入分开

- `valid=true, obstacles=[]`：点云可信地没看到障碍；
- `valid=false`：点云目前不可信；
- 视觉 `visible=false`：当前不能精确使用该门/环中心，但安全搜索仍可继续；
- passage/recognition 流超时：感知链路本身失效。

### 规则四：失败要显式

任务输入失效进入 SAFE_HOLD；持续不可恢复进入 ABORT，并在飞控仍可控时请求降落。避障不能停发 setpoint，任务控制不能拿历史位姿硬穿。

### 规则五：唯一写权限

`planning_avoidance` 是 `/mavros/setpoint_raw/local` 的唯一生产发布者。mission_control 只发 goal/state 和调 Service，避免两个节点争夺飞机控制权。

## 5. 正常状态主线

```text
INIT
 -> TAKEOFF
 -> HOVER_3S
 -> CROSS_OBSTACLES
 -> GATE_ALIGN
 -> GATE_CROSS
 -> GATE_ALIGN
 -> GATE_CROSS
 -> QR_INSPECT
 -> PAD_SEARCH
 -> PAD_APPROACH
 -> LAND
 -> DONE
```

| 阶段 | 发生了什么 |
| --- | --- |
| INIT | 等飞控、map 位姿、连续 setpoint，请求并确认 OFFBOARD |
| TAKEOFF | 解锁，到 `(0,0,1.2)` |
| HOVER_3S | 在容差内稳定 3 秒 |
| CROSS_OBSTACLES | 先升到 2.0 m，再穿到 `x=6.5` |
| GATE_ALIGN | 搜索当前门，到安全观测点，三帧可见后锁存中心并到门前 |
| GATE_CROSS | 沿锁存中心做一次有限穿越，越窗则安全重对齐 |
| QR_INSPECT | 同一二维码连续 3 个不同图像周期 |
| PAD_SEARCH | 依次检查三个图片候选点，只接受 QR 对应类别 |
| PAD_APPROACH | 到匹配图片上方，LAND 前再做新鲜度/类别/区域复核 |
| LAND | 请求自动降落，低高度稳定后 DONE |

异常状态：

- `SAFE_HOLD`：在当前安全位置保持，检查 blocker，连续稳定恢复才继续；
- `ABORT`：不可恢复终止，可能时请求降落；
- `DONE`：任务终态。

## 6. 最终结果

### 最终快照

- 最终生产代码基线：`ef1e4fb`
- CI：run `47491585056` 通过
- 最终整机候选：`b8afaae`
- 关系：`ef1e4fb` 相对 `b8afaae` 只增加交付文档，生产代码一致
- 本工作区重新执行：集成状态机 `61/61`，启动契约 `6/6`

### 核心三 seed

| seed | QR | 最终状态 | 关键证据 |
| ---: | --- | --- | --- |
| 42 | `doubao` | DONE 69.60 s | 30.85 s 实际触发首门途中 hint |
| 7 | `qianwen` | DONE 73.50 s | 第二布局完整闭环 |
| 2026 | `pangu` | DONE 75.45 s | 32.00 s 触发 hint；#113 后两门错侧 0 |

### 补充架构

seed 2 原图诊断架次：

- `doubao`；
- 92.85 s DONE；
- 原始相机包与视觉审计均上传 Release；
- PASS 来自正常搜索点 4 的三帧确认，不能写成 hint 分支端到端验证。

## 7. 任务书得分项怎么看

| 得分项 | 当前实现 | 最终证据 |
| --- | --- | --- |
| 起飞并悬停 1.2 m 三秒 | INIT/TAKEOFF/HOVER_3S | 三 seed 均进入并离开 |
| 穿柱区 | 点云障碍、APF、硬安全层、2 m 航线 | 三 seed 均进入门区 |
| 穿门或穿环 | 默认两道门 | 三 seed 均到 QR 阶段 |
| 二维码 | 三类别多周期确认 | `doubao/qianwen/pangu` |
| 对应图片降落 | 类别、候选区、LAND 前复核 | 三 seed 均 DONE；seed2 原图链审计 |

任务书文字中的总分与分项相加存在数字不一致。答辩时不自行修改官方口径，只引用具体得分行。

## 8. 最终实现中最重要的四个修复

### 动态首门与六点搜索

首门门道随 seed 改变。任务节点从当前 run 的布局参数得到门面前安全观测点，并按两个高度 × 三个合法门道搜索。布局不提供可见性，也不直接生成穿越中心。

### 稳定途中 hint

飞机未到旧搜索点但已稳定看到门时，可以切换到任务书合法门道；仍必须重新完整 XYZ 到点并重新三帧可见。seed 42 和 2026 实际触发。

### 越窗后重新对齐

GATE_CROSS 横向/高度越窗时，旧中心失效。系统在安全位置 SAFE_HOLD，恢复后回 GATE_ALIGN 搜索，不再在窗外等待旧 CROSS 条件。

### 恢复去抖与锚点稳定

SAFE_HOLD 所有 blocker 连续清除 2 秒才返回；避障使用预测锚定和 episode 闩锁，避免每次闪断换锚点累积漂移。seed 2026 的振荡段由 11 段降到 1 段，单段漂移由 0.753 m 降到 0.177 m。

## 9. 视觉与点云的典型失败

### 视觉第二门错侧

seed 2026 早期 gate/2 有 63 个可见 stamp 落在 y≈1.5，而真实 lane 是 y=3.5，导致越窗 SAFE_HOLD。

修复前：墙段跨开口检查主要适用于 gate/1。

修复后：PR #113 把 gap-spanning wall guard 扩展到两道门。最终 seed 2026 原图复飞中两门错侧为 0。

### 近柱 Livox 零回波

seed 42 某些最近接近时刻，原始 Livox 在柱心 0.5 m 内没有任何回波，最近回波距轴约 1.957 m。

这意味着不是 PCL 过滤掉柱体，而是传感器在该姿态下没有输入。点云不能凭空生成障碍；默认策略是柱区提高航线，并把 #80 保留为已知边界。

## 10. 当前完成度

### 可以提交的

- 基础主线代码与默认 launch；
- 动态随机门与两高度三 lane 搜索；
- QR 三类别、PAD 类别/区域、LAND 前复核；
- 点云 valid 失败语义、近场算法和避障安全层；
- 核心三 seed 整机 3/3；
- seed2 原图架次和视觉审计；
- 最终 CI、Markdown 答辩材料与证据链接。

### 必须公开保留的

- 10-seed 未完成；
- 门 + 环双项未实现；
- 低空近柱零回波仍是硬件/传感器可见性边界；
- 受控固定高度、固定偏航和全部注入失锁未穷尽；
- 最终三 seed 没有重新测量全部落点误差和碰撞净空；
- 现场完整 Gazebo 演示依赖标准 VM，不把临时环境失败当成算法结论。

## 11. 团队合作到底体现在哪里

不是“四个人把代码放进一个 launch”，而是共同固定了：

1. 统一 `map` 坐标；
2. 统一 ROS 消息时间；
3. 统一 `valid/visible/空数组/超时` 语义；
4. 统一任务 state 对避障的含义；
5. 唯一 setpoint 所有者；
6. 失败时任务层安全悬停、避障连续输出；
7. 所有跨组数据按 Release + SHA-256 + seed + commit 交接；
8. 结论按单测、回放、单 seed、多 seed 分级，不跨级冒充。

## 12. 推荐收尾句

> 我们的基础主线已经在三个不同随机布局上闭环，并且能在动态门、越窗、视觉错侧和安全恢复等真实失败后给出代码修复和数据证据。当前没有宣称门环双项、10-seed 或近柱零回波已经完成；这些边界被保留下来，是因为团队能分清“代码有设计”“测试通过”“实飞闭环”和“仍然不可见”的区别。
