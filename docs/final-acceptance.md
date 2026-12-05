# 第五关最终验收报告

> 验收日期：2026-12-05
>
> 最终生产代码基线：`ef1e4fb`
>
> 最终整机候选：`b8afaae`
>
> 环境：Ubuntu 20.04、ROS Noetic、PX4 SITL、Gazebo Classic 11
>
> 执行方式：单实例 Gazebo，串行跑 seed；数据同步使用 GitHub Release

## 1. 最终结论

基础任务主线达到可提交评测状态：

```text
INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES
     -> GATE_ALIGN -> GATE_CROSS
     -> GATE_ALIGN -> GATE_CROSS
     -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE
```

最终候选的核心 seed 42、7、2026 为 **3/3 DONE**：

| seed | QR | 最终状态 | ROS 完成时刻 | 特殊证据 |
| ---: | --- | --- | ---: | --- |
| 42 | `doubao` | DONE | 69.60 s | 30.85 s 实际触发首门稳定途中 hint |
| 7 | `qianwen` | DONE | 73.50 s | 第二个动态布局完整闭环 |
| 2026 | `pangu` | DONE | 75.45 s | 32.00 s 触发 hint；#113 后两门错侧为 0 |

补充 seed 2 原始相机诊断架次为 **PASS**：

- QR `doubao`；
- 92.85 s DONE；
- 视觉发布链、门/QR/PAD 时序和状态消费完成独立审计；
- 该架次没有触发 hint，PASS 来自正常搜索点 4 的三帧锁存。

**完成度口径：** 核心三 seed 3/3，另有 seed2 原图闭环；不是 10/10，不是门+环双项，不是近柱零回波修复。

## 2. 代码版本关系

`b8afaae` 是整机验证候选。`ef1e4fb` 是最终生产代码基线。

```bash
git diff --name-only b8afaae..ef1e4fb
```

差异只有：

```text
src/mission_control/docs/validation.md
src/perception_vision/docs/final-handoff.md
```

因此可以准确表述：

> 最终候选的整机证据对应 `b8afaae`；最终生产代码基线 `ef1e4fb` 与候选一致，后续只增加验收和视觉交接文档。

不能反向说成“后续所有文档提交都在 b8afaae 整机运行中”。

## 3. 最终代码包含的关键能力

| 能力 | 实现 | 对应问题 |
| --- | --- | --- |
| 动态首门布局 | 地图原子参数 `gate1=(x,y,run_id,frame)`，任务生成门前 0.56 m 观测点 | 固定点只适配 seed42 |
| 两高度三 lane 搜索 | 1.60/2.28 m × 三个任务书合法 lane | 随机门道看不到 |
| 稳定途中 hint | 已稳定看到但未到搜索点时，下一站切到合法 lane | seed2 已看见却被换点清零 |
| 三 stamp 多周期 | 只累计不同 `header.stamp` 的当前 kind/index visible | 单帧误检、重复回调 |
| 锁存和有界穿越 | 完整 XYZ 到点，保存中心，再固定 ±0.8 m 穿越 | 近门失锁和中心漂移 |
| 越窗重新对齐 | 越出横向/高度窗口后撤旧路径，恢复回 GATE_ALIGN | 在窗外等待旧 CROSS blocker |
| 恢复去抖 | 所有 blocker 连续清除 2 s 才恢复 | GATE_CROSS/SAFE_HOLD 振荡 |
| 预测锚定 | 规划层在 SAFE_HOLD 冻结合理安全点 | 重入漂移和入场过冲 |
| gate/2 侧墙保护 | 两道门统一 gap-spanning wall guard | seed2026 门/2 错侧 |
| QR/PAD 防护 | 三周期 QR、类别匹配、候选区、LAND 前复核 | 二维码被当图片、错误降落 |

`RETURN_CORRIDOR` 只有状态名，配置中 `return_corridor_enabled=true` 会被拒绝。门+环双项没有启用。

## 4. 构建与测试

### 最终生产代码基线

| 项 | 结果 | 说明 |
| --- | --- | --- |
| GitHub Actions | run `47491585056` 通过 | 最终 `ef1e4fb` |
| 集成纯逻辑/边界 | 61/61 | 2026-12-05 在文档收尾时重新执行 |
| 集成启动契约 | 6/6 | 重新执行 |
| VM mission_control | 67/67 | 两个最终任务修复叠加后 |
| Python/launch/Markdown 自检 | 以 CI 和本文档检查为准 | 不虚报最终全量 VM 测试数 |

最终代码 CI：

https://github.com/MeowCanFly/airhust-task5/actions/runs/47491585056

### 历史 `cdda418`

历史快照曾记录：

- 全工作区 `catkin_make` 通过；
- `catkin_test_results` 为 258 tests，0 errors/failures/skips；
- mission_control 47/47、启动契约 6/6；
- seed 42/7/2026 落点误差 0.145/0.221/0.117 m；
- 柱体最小净空 0.597/0.703/0.677 m；
- 门墙碰撞采样 0。

这些数据保留为历史证据。最终 `ef1e4fb` 没有重新执行“全工作区 258 项 + 全部落点/碰撞真值”组合，因此不能把它们改写成最终提交现场数字。

## 5. 动态布局

首门布局参数在最终证据中为：

| seed | gate1 `(x,y)` map | 主要意义 |
| ---: | --- | --- |
| 42 | `(8.611, 1.500)` | y=1.5 门道，hint 真实触发 |
| 7 | `(9.448, 2.500)` | x/y 与 seed42 不同 |
| 2026 | `(8.819, 1.500)` | y=1.5 门道，hint 真实触发 |
| 2 | `(8.592, 2.500)` | 原图诊断点 4 正常锁存 |

布局值只用于观察点，不直接提供给视觉 `visible` 或穿越中心。

## 6. 门区最终证据

### seed 42 hint

- 30.400/30.600/30.800 s 连续三个不同图像 stamp，gate/1 visible；
- 30.850 s 日志记录 `redirects observation to lane 1.50`；
- 32.200 s center committed；
- 32.901 s `GATE_ALIGN -> GATE_CROSS`；
- 最终 69.60 s DONE。

### seed 7

- 动态 gate1 为 `(9.448, 2.500)`；
- 完整两门和 QR/PAD/LAND 到 DONE；
- 作为不同随机布局证据，不替代 seed42 的 hint 证据。

### seed 2026 #113

修复前：

- gate/2 真实 lane y=3.5；
- 110 个 visible stamp 中 63 个错报在 y≈1.5；
- 最大侧向误差约 2 m；
- 导致越窗 SAFE_HOLD。

修复后：

- 默认 launch 原图复飞；
- gate1 102 个唯一可见 stamp，错侧 0；
- gate2 47 个唯一可见 stamp、最长连续 38，错侧 0；
- 两门完成并最终 DONE；
- 两路视觉各 441 条，序号缺口 0、重复 stamp 0。

### seed 2 途中 hint 边界

seed 2 原图架次：

- 发布链 1074 条，seq 缺口 0；
- gate/1 20 个唯一 visible stamp，最长连续 10，错侧 0；
- 56.161/56.361/56.561 s 在搜索点 4 连续三帧；
- 56.600 s committed；
- PR114 的 hint 分支**没有执行**。

因此 seed2 证明 hint 修复无回归，不证明 hint 分支本身；hint 的端到端证据由 seed42/2026 提供。

## 7. 安全与恢复证据

### SAFE_HOLD 振荡

#109 + #112 + #110 后：

- seed 2026 SAFE_HOLD 振荡由 11 段降至 1 段；
- 单段漂移由 0.753 m 降至 0.177 m；
- 恢复要求所有 blocker 连续清除 2 s；
- 超过 15 s 不恢复仍 ABORT，不变成无限悬停。

### 越窗

seed2 旧失败在 59.80 s `GATE_CROSS` 越窗后，安全位置看不到门，旧恢复 blocker 要求可见目标，15 s 后 ABORT。

当前逻辑：

- 越窗时撤销旧中心；
- SAFE_HOLD 记录 `realign_after_cross`；
- passage 流新鲜 valid 时，即使数组为空也恢复回 `GATE_ALIGN`；
- 普通 SAFE_HOLD 仍要求新鲜可见目标。

### 近柱 Livox 边界

有原始回波时：

- `#94` 点云 + `#91` 避障联合链路验证速度从 `0.800` 降到 `0.150755 m/s`。

低空最近接近点：

- seed42 某些时刻最近柱心约 `(2.0777,-0.1049,1.2995)`，中心距约 0.2258 m；
- 同一时刻柱心 0.5 m 内原始 Livox 回波为 0；
- 最近回波距轴约 1.957 m；
- 点云没有输入可处理。

当前任务策略是柱区入口升到 2.0 m，高于 1.5 m 柱体并保留机体余量。`#80` 保持 open，作为传感器 FOV/回波边界，不声称近距联合闭环已完全关闭。

## 8. 证据文件

### 最终三 seed 最小遥测

```text
~/airhust_data/final-10seed-b8afaae/seed42-20261205-141950/
~/airhust_data/final-10seed-b8afaae/seed7-20261205-142956/
~/airhust_data/final-10seed-b8afaae/seed2026-20261205-143959/
```

### seed2 原图

Release `m2-sim-data-v1`：

- [raw bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-raw-camera-20261205.bag)
- raw SHA-256：
  `f490edf57d092fa464c1b039045afab7d7852f5619e670308f76a21656b3c5bf`
- [visual audit](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-visual-audit-20261205.tar.gz)
- audit SHA-256：
  `9e765d8e0831059c1249dc6cf669c25195b3d0b2f44006bddf0ae29b5590bd3e`

### seed42 hint

- [minimal telemetry](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-pr114-hint-pass-minimal-telemetry-20261205.bag)
  SHA-256：
  `a37fe46684608c0bb53a4ba41d382d5c639d8dd4e3303ea8b85d69df70e4675e`
- [visual audit](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed42-pr114-hint-pass-visual-audit-20261205.tar.gz)
  SHA-256：
  `65d69f3351ec49013d36b282110b50a5bc19a30abaa038f3695e04fc9209ba9e`

### #113 seed2026

- [evidence tar](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-evidence-20261205.tar.gz)
  SHA-256：
  `292b309ab26462b8f59126087c6814e393ba17eb58421fc2714ad9d367b027fa`
- [raw bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-final-raw-camera-20261205.bag)
  SHA-256：
  `7c160aa1c5b596d88031da0051685f17043659c4b93bbf20f418264d15e833e7`

上传和下载回校验规则见根 `AGENTS.md`。答辩展示前应重新运行 `sha256sum`，不使用未核对的缓存副本。

## 9. 复现步骤

### 环境

标准 VM 需要：

- Ubuntu 20.04 / ROS Noetic；
- PX4 SITL、Gazebo Classic；
- Livox ROS1 driver/消息 underlay；
- MAVROS；
- 视觉模型和 Python 依赖；
- 可用图形会话以产生相机图像。

### 构建

```bash
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
export AIRHUST_PX4_DIR="$HOME/PX4-Autopilot"
export ROS_PACKAGE_PATH="$AIRHUST_PX4_DIR:$AIRHUST_PX4_DIR/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
export GAZEBO_PLUGIN_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
export GAZEBO_MODEL_PATH="$AIRHUST_PX4_DIR/Tools/simulation/gazebo/sitl_gazebo/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export LD_LIBRARY_PATH="$HOME/airhust_ws/devel/lib:$AIRHUST_PX4_DIR/build/px4_sitl_default/build_gazebo${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
catkin_make -j2
source devel/setup.bash --extend
```

### 单 seed

```bash
export DISPLAY=:0
roslaunch mission_control bringup.launch seed:=42 gui:=false interactive:=false
```

确认上一个 `roslaunch`、Gazebo、PX4 全退出后，再串行运行 seed 7、2026。禁止并行 Gazebo。

### 复用最小遥测

先执行 `rosbag info` 核对 topics 和时间窗，再将 bag 与 `validation.md`、状态 summary 和视觉审计一起使用。最小 telemetry 不包含原图时，不能重跑视觉检测器。

## 10. 验收判断

### 基础主线可以提交的理由

1. 最终代码在三个不同动态布局到 DONE；
2. QR 三类内容均命中；
3. 状态机、规划、视觉、点云和 bringup 有自动测试/CI；
4. 动态门、越窗和视觉错侧都有真实修复证据；
5. seed2 有原图闭环和发布链审计；
6. 失败语义明确，无真值进入生产控制；
7. 残余风险已公开，不依赖夸大结论。

### 不能用于宣称

- 全随机布局大样本通过；
- 双项门环加分；
- 近柱零回波修复；
- 全部异常注入完成；
- 最终提交全量 VM 测试仍等于 258；
- 最终三 seed 已重新验证所有 land/collision 真值。

## 11. 答辩最终口径

> 最终生产代码基线 `ef1e4fb` 与整机候选 `b8afaae` 一致。核心 seed 42、7、2026 三个不同随机布局均到 DONE，seed2 原图架次通过并完成视觉审计。动态首门、稳定途中 hint、越窗重新对齐、恢复去抖和第二门侧墙保护都有对应代码和证据。当前仍明确保留 10-seed、门环双项、低空近柱原始零回波和全部受控异常实验这些边界；基础主线可以提交，扩展专项没有被写成已完成。
