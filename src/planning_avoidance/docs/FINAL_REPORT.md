# planning_avoidance 最终验收与答辩材料

> 文档格式约定：本模块新增、修改的说明、验收、交接和答辩材料统一使用 Markdown。
> 本文件是唯一最终报告，不生成 Word/PDF 交付件；`docs/第五关任务书.pdf` 仅作为只读依据。
>
> 归档日期：2026-12-05
>
> 文档状态：本文件是历史验收附录，保留既有测试和回放数据，不代表当前最终候选。
>
> 当前生产代码基线：`ef1e4fb`
>
> 当前整机候选：`b8afaae`
>
> 完整零基础讲解以
> [`DEFENSE_AND_CODE_GUIDE.md`](DEFENSE_AND_CODE_GUIDE.md) 为准。
>
> `cdda418` 仅作为历史验收候选记录，不得引用于当前生产/评测结论。
>
> 集成评审/总协调线程：`01a242a4-9d6b-7560-9938-2e3056ef7112`
> （标题“完成第五关并准备评测”）

## 1. 分支、提交与 PR

### 近距制动与短暂漏检记忆

- 分支：`fix/planning_avoidance-near-range-stop`
- Commit：`e03950374652ee1c8b8552853fd48bc1a94058dd`
- PR：[#91](https://github.com/MeowCanFly/airhust-task5/pull/91)
- Merge commit：`0e4fda3af72241d2a4a1fe57fa186d009ac267cb`
- 关联：`Refs #80`

### 门/环观测点有界偏航扫描

- 分支：`feat/planning_avoidance-align-observe-yaw-scan`
- Commit：`5ee7595fe1bec4c2260da65b28e924120888dc8c`
- PR：[#96](https://github.com/MeowCanFly/airhust-task5/pull/96)
- Merge commit：`da8296f4590693dd127e028295722e369e75fb9a`
- 关联：`Refs #13 #47`

## 2. 改动范围

全部改动位于 `src/planning_avoidance`：

- `scripts/apf_core.py`
- `scripts/avoidance_node.py`
- `scripts/selfcheck.py`
- `launch/avoidance.launch`
- `tests/test_apf_core.py`
- `tests/test_avoidance_node.py`
- `tests/test_selfcheck.py`
- `README.md`
- `docs/FINAL_REPORT.md`

未修改 `mission_msgs`、`docs/interfaces.md`、topic、状态名或其他功能包。

## 3. 实现摘要

### 3.1 近距制动安全层

安全净距定义：

```text
柱心距 - obstacle.radius - body_half_width
```

默认 `body_half_width=0.235 m`。

- 净距大于 `near_slow_surface=0.65 m`：不干预 APF。
- 净距在 `0.10–0.65 m`：按净距线性压低速度。
- 净距不大于 `near_stop_surface=0.10 m`：删除朝柱心速度，仅保留不超过
  `near_stop_speed=0.15 m/s` 的切向/离开速度。
- 柱心距小于 `0.15 m`：水平速度归零。

该层位于原 APF 输出之后，不通过调整 `rho0`、`eta`、`rep_max` 改变原有避障行为。

### 3.2 短暂漏检安全记忆

- 默认 `near_obstacle_memory=0.35 s`。
- 只作用于 `CROSS_OBSTACLES`。
- 只记忆真实收到的近邻障碍。
- 近邻后的有效空列表在窗口内沿用最近障碍。
- 记忆过期后，有效空列表恢复契约定义的正常飞行语义。
- `valid=false` 和障碍输入超时仍立即安全悬停。
- 记忆不写回 `ObstacleArray`，不改变接口语义。

### 3.3 门/环观测点偏航扫描

- 仅 `GATE_ALIGN`、`RING_ALIGN` 且 `cmd.reached=true` 时启用。
- XY、z 和速度保持在观测点。
- 默认围绕冻结中心航向扫描 `±60°`，角速度 `20°/s`。
- 三角轨迹先扫正侧，到达边界后反向。
- goal 变化、离开 reached、状态切换、SAFE_HOLD、超时或无目标立即停止。
- `GATE_CROSS`、`RING_CROSS` 永不扫描。

默认角序列（0.5 s 采样）：

```text
0,+10,+20,+30,+40,+50,+60,+50,+40...°
```

## 4. 参数

| 参数 | 默认值 | 说明 |
| --- | ---: | --- |
| `~body_half_width` | 0.235 m | iris 径向碰撞半宽 |
| `~near_stop_surface` | 0.10 m | 硬制动净距 |
| `~near_slow_surface` | 0.65 m | 线性限速起点 |
| `~near_stop_speed` | 0.15 m/s | 硬区切向/离开速度上限 |
| `~near_obstacle_memory` | 0.35 s | CROSS_OBSTACLES 近邻短时记忆 |
| `~align_yaw_scan_limit_deg` | 60° | 观测点偏航扫描半幅 |
| `~align_yaw_scan_rate_deg` | 20°/s | 观测点偏航扫描角速度 |

单独启动 planning 节点时可直接使用：

```bash
roslaunch planning_avoidance avoidance.launch \
  align_yaw_scan_limit_deg:=60 \
  align_yaw_scan_rate_deg:=20
```

`mission_control/bringup.launch` 包含该 launch，默认值会自动生效。当前集成入口没有转发
扫描半幅/角速度覆盖参数；如需在完整 bringup 中覆盖，需要由 mission_control 另行增加
参数转发。

## 5. 验证结果

### 5.1 自动化测试

- `test_apf_core.py`：44/44
- `test_avoidance_node.py`：66/66
- `test_selfcheck.py`：26/26
- `test_layout_regression.py`：100 布局 × 5 航线 = 500/500
- Linux/Noetic VM 精确构建 PR #96：`catkin_make` 成功
- VM 规划包测试：137 tests，0 errors，0 failures
- 历史候选 VM 全工作区（`cdda418`，历史验收附录）：258 tests，0 errors，0 failures，0 skipped
- Python 3.8 AST、launch/package XML、import 审计、`git diff --check`：通过

集成侧独立审计补充（不等同于规划包测试或三 seed 验收）：

- 审计基线为 `cb197bd`；临时工作区只修改 `src/mission_control/**`。
- 集成侧在该临时工作区完成 `catkin_make`。
- 全仓 catkin 测试为 250/250 通过。
- 该 250/250 是当前代码的构建/测试证据，不是三 seed 任务完成证据。

布局回归结果：

- 柱面最小间距：0.327 m
- 墙面最小间距：0.377 m
- 平均用时：11.8 s

### 5.2 接口与安全语义

已覆盖：

- `ObstacleArray.valid=true, obstacles=[]` 的正常语义。
- `valid=false` 在 `CROSS_OBSTACLES` 中立即悬停。
- 障碍输入超时立即悬停。
- 位姿/状态/FCU 失效保持。
- `GATE_CROSS` / `RING_CROSS` 不执行观测扫描，并把机头固定到 `~cross_yaw=0`，
  与门环 map `+x` 轴一致，减少斜机身擦墙。
- goal 更新、状态切换和安全保持会中止扫描。
- 近距制动、延迟空列表、记忆过期、近邻重现和逃逸。

## 6. seed 42 真实链路复核

### 6.1 `4e5bef1` full-pass

- 最近 pillar_6 中心距：0.401225 m
- 柱面距：0.301225 m
- 机体包络净空：0.066225 m
- 最近点 setpoint：约 0.800 m/s
- 最近点没有 pillar_6 对应的 `ObstacleArray`
- 原始 Livox 中存在 pillar_6 回波，但近顶回波垂直跨度低于点云旧门限

该架次证明：安全层本应制动，但实际输入中没有对应近邻障碍。

### 6.2 `4efe8de` 联合 retry

- Gazebo world 最近 pillar_6 中心距约 0.2898 m
- 水平柱面距约 0.1898 m
- 最近 setpoint 仍约 0.800 m/s
- 20.5–25.1 s 的原始 Livox 没有 pillar_6 近邻回波
- 因此 PR #91 未收到可触发硬制动的 pillar_6
- 后续 pillar_4 进入线性限速区时，理论限速 0.520 m/s，实际 setpoint 0.520 m/s
- 最近 pillar_6 按碰撞盒计算有约 4.2 cm 垂直净空，未确认接触

最终结论：

- PR #91 的线性限速和状态限制已在真实链路生效。
- pillar_6 硬制动尚未完成真实闭环验证。
- 根因是感知视场和原始回波缺失，不能通过继续延长 planning 记忆或调整 APF 参数解决。

### 6.3 当前三 seed 口径

- 历史集成候选 `cdda418` 当时记录的完成度为 **3/3**；该结果不自动继承到当前候选 `b8afaae`。
- seed 42/7/2026 均完成完整主线，且三轮均无柱体/门墙几何碰撞采样。
- 规划入参、状态切换、setpoint 与 Gazebo 真值在同一历史候选下核对。
- 单 seed 历史 PASS、当前单元/集成测试通过，都不能写成“三 seed 全部通过”。
- 本模块 seed 42 的 pillar_6 近距硬制动仍缺一次含有真实近邻障碍输出的联合复飞。

## 7. 未解决风险

1. seed 42 近邻 pillar_6 若持续不进入 `ObstacleArray`，规划层无法保护接口中不存在的障碍。
2. `cdda418` 历史记录为三 seed 3/3；当前候选 `b8afaae` 的结论必须依据其对应运行记录，不能自动继承。
3. 0.35 s 记忆只适用于短时漏检，不能覆盖数秒级感知中断。
4. 近距包络使用 `body_half_width` 径向圆近似，未建模机体航向相关的矩形对角。
5. 观测点偏航扫描已完成节点测试，仍需 seed 7 整机复飞确认门角入画与状态恢复。
6. 完整 bringup 尚未暴露扫描幅度/速度覆盖参数；默认值可用。
7. #80 保持打开，直到可见近邻 pillar_6 的联合复飞通过。

## 8. 答辩素材

### 8.1 具体工作

我负责第五关人工势场避障节点，完成障碍斥力、切向绕行、静态墙体和边界约束，并针对
seed 42 暴露出的近距制动、短时漏检和门观测视野问题补强控制安全层。

### 8.2 方案实现

近距制动使用“中心距减柱半径减机体碰撞半宽”的真实净距，分层执行线性限速、
朝障碍分量删除和碰撞包络零速。短时漏检只在 `CROSS_OBSTACLES` 内保存最近近邻，
严格限制记忆时长且不改变接口正常空列表语义。门/环观测时，只在到达观测点后围绕
冻结航向做有界扫描；视觉对齐提交后的穿越阶段固定机头沿 map `+x`。

### 8.3 代码拆解

- `apf_core.py`：引力、斥力、切向绕行、边界、墙体和近距安全层。
- `avoidance_node.py`：ROS 输入、状态机、超时悬停、近距记忆和偏航扫描。
- `avoidance.launch`：所有安全、记忆和扫描参数。
- 四个测试文件：核心数学、节点契约、自检和 500 航线布局回归。

### 8.4 学习体会

安全控制不能只检查 APF 是否“有斥力”，还要验证输入是否真实、时间是否有效以及
接口语义是否被破坏。先写失败测试再看实际 rosbag，可以区分算法问题和感知数据问题，
避免用调参掩盖链路缺口。把短时记忆限制在具体任务阶段和有限时间，也让我理解了
“安全兜底”和“永久障碍地图”是两种不同的设计。

