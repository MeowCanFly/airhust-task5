# 第五关视觉模块历史验收附录

本文档仅使用 Markdown 归档。任务书 PDF 只作为只读依据，本模块没有生成 Word 或 PDF 交付件。

## 版本说明

- 当前生产代码基线为 `ef1e4fb`，整机验收候选为 `b8afaae`。完整零基础讲解以[答辩与代码讲解手册](defense-guide.md)为准。
- 历史视觉修复 PR #113 从 `fix/perception_vision-gate2-side-opening` 合入，提交为 `27b776b`。
- PR #113 包含两项第二门回归：两侧开口统一使用墙段保护，以及连续观测确认后锁定门道。
- 视觉节点继续遵守 [interfaces.md](../../../docs/interfaces.md)：5 Hz 发布 `/vision/recognitions` 和 `/vision/passage_targets`，不控制飞行状态，不发布 setpoint，不读取 Gazebo 真值参与控制。

## 已合入的视觉改动

| PR | 合入提交 | 内容 |
| --- | --- | --- |
| #67 | 主线历史提交 | 首门贴墙、遮挡和错误侧候选补检 |
| #70 | 主线历史提交 | 第二门近门候选与有界姿态重投影 |
| #77 | `02a9ceb` | 第二门低位接近检测 |
| #82 | `11a6088` | 第二门航向偏差候选 |
| #88 | `49b6ca4` | 二维码被 YOLO 误识别为 PAD；拒绝图像边界裁切框直接定位 |
| #93 | `1926145` | 第二门穿越段近地高度/姿态补检及裁切墙段处理 |
| #95 | `9ee1a5d` | PAD 进入近边裁切后的受限同类跟踪 |
| #113 | `27b776b` | 第二门墙段跨开口保护；已确认门道不随后续无关边缘切换 |

PR #95 修改：

- `src/perception_vision/scripts/detectors/pad.py`
- `src/perception_vision/scripts/vision_node.py`
- `src/perception_vision/launch/pad.launch`
- `src/perception_vision/test/test_pad_detector.py`
- `src/perception_vision/README.md`

## 关键实现

### 输入与发布

`vision_node.py` 只使用图像、CameraInfo 和 MAVROS pose。图像或位姿超过 0.5 s、缺少标定、时间回退或图像无法解码时发布空数组。所有输出保留输入图像时间戳，不使用旧识别结果伪造当前观测。

同一 5 Hz 周期内：

- QR 和 PAD 标签按约定发布为 `qr:<类别>`、`pad:<类别>`。
- 同一标签只保留最高置信度结果。
- QR 中心落入 YOLO PAD 框时，该 PAD 被丢弃，解决二维码位置误触发图片降落。
- 普通裁切 PAD 框不允许直接投影。PR #95 仅在上一次完整框之后、1.3 s 和 8 帧内，并且置信度、框 IoU、地图中心跳变都满足约束时允许延续。

### 首门与第二门

`passage.py` 从名义地图几何生成有限候选，用当前图像边缘评分；历史中心只缩小搜索范围，不能单独产生 `visible=true`。

- 首门包含首进门约束、遮挡拒斥、错误侧检查和门型一致性检查。
- 第二门包含低位接近、穿越段高度/姿态假设及近地裁切墙段补检。
- 两道门的所有侧向开口都检查镜像开口内是否存在连续墙段，墙段不能伪装成另一侧门。
- 两张新图像确认同一门道后，输出锁定该车道；门后或下一任务状态中的无关地面边缘不能把第二门切到另一侧。
- 所有第二门重试都要求新图像、正确中通道、地图中心范围和当前帧开口净空。
- 空白、遮挡、断流、无新图像、错侧、过期先验均不能直接输出当前有效目标。

### PAD 连续性

seed 2026 的 `pangu` 在 73.404–74.404 s 始终被 ONNX 以 0.963–0.972 的置信度检出，但包围框底部离开图像。PR #95 没有放宽首次定位，而是允许完整框建立的同类轨迹在上述硬时限内使用当前裁切框。

## 实际验证

### 全包测试

- 历史候选 `cdda418` 在 Noetic VM：全工作区 **258 tests, 0 errors, 0 failures, 0 skipped**。
- PR #95 修改后的 `perception_vision`：**36 tests, 0 errors, 0 failures, 0 skipped**。
- PR #113 修改后的 `perception_vision`：**38 tests, 0 errors, 0 failures, 0 skipped**。
- PR #95 的 GitHub Actions build 通过。

### 第二门 ROS 节点回放

最终证据包：[issue13-gate2-cross-idle-node-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/issue13-gate2-cross-idle-node-20261205.tar.gz)

SHA-256：`e9f482b3ce34712dc283b536d5e9471148e028917ae3b0429e8c3ae6e6e37cd4`

| 场景 | 正确 gate/2：主线 → 候选 | 原始低分 | 回调 ≥200 ms | 错侧 |
| --- | ---: | ---: | ---: | ---: |
| #83 穿越失败窗 124 帧 | 21 → 57 | 124 / 124 | 0 → 2 | 0 |
| f9eee83 可穿越窗 96 帧 | 33 → 34 | 95 / 95 | 0 → 6 | 0 |
| #85 对准失败窗 99 帧 | 11 → 18 | 91 / 91 | 1 → 1 | 0 |
| seed 42 观测失败窗 111 帧 | 4 → 24 | 111 / 111 | 6 → 10 | 0 |
| seed 6 | 113/135 → 113/135；近门 13/13 | 34 / 34 | 0 / 0 | 0 |
| seed 2026 | 116/136 → 116/136；近门 13/13 | 33 / 33 | 1 → 0 | 0 |

全部场景均为 0 漏回调、0 未处理有效输入、0 发布缺口、0 序号缺口。候选少数搜索帧达到 200–273 ms，但实际两路发布完整。

### seed 2026 第二门错侧闭环

最小遥测审计最初发现 gate/2 真值为 `(11.5, 3.5)` 时，110 个可见帧中有 63 帧输出
`y≈1.5`。首轮原始相机复飞仍留下 1 个 `QR_INSPECT` 门后错侧帧，说明仅拒绝跨开口墙段
还不够，必须同时锁定已确认门道。

最终源码 `bc00269` 使用默认 launch、GUI、seed 2026、原始相机和 MAVROS 位姿完成：

- 全程 `GATE_ALIGN -> GATE_CROSS -> QR_INSPECT -> PAD_SEARCH -> LAND -> DONE`。
- `DONE` 仿真时间：`88.451 s`。
- passage 与 recognition 各 441 条，序号缺口 0，重复 header stamp 0。
- gate/1 可见 102 个唯一 stamp，错侧 0。
- gate/2 可见 47 个唯一 stamp，最长连续 38，错侧 0，最大水平中心误差 12.0 cm。
- QR 为 `pangu`。
- 两路视觉最大发布间隔分别为 0.203、0.258 s。

同一包的门前窗口 `42.0–54.5 s` 再做同图、同 CameraInfo、同位姿节点回放：

| 版本 | 正确 gate/2 | gate/2 错侧 | 回调 P95/最大 | 搜索截断 | ≥200 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| 主线 | 32 / 126 | 5 | 75.4 / 148.5 ms | 0 | 0 |
| PR #113 | 32 / 126 | 0 | 73.4 / 127.4 ms | 0 | 0 |

最终证据包：[pr113-seed2026-evidence-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-evidence-20261205.tar.gz)，SHA-256 `292b309ab26462b8f59126087c6814e393ba17eb58421fc2714ad9d367b027fa`。

最终原始相机包：[pr113-seed2026-final-raw-camera-20261205.bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-final-raw-camera-20261205.bag)，SHA-256 `7c160aa1c5b596d88031da0051685f17043659c4b93bbf20f418264d15e833e7`。

修复前原始相机包：[pr113-seed2026-pre-lane-lock-raw-camera-20261205.bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-pre-lane-lock-raw-camera-20261205.bag)，SHA-256 `f8c9dbb08f72d701f77fd9a160d6884fcce4aa52e349f34db8e061a5e9b41cbe`。

### seed 2 首门集成复核

联合修复的 seed 2 原图架次在 `92.851 s` 到达 `DONE`，动态 gate/1 为
`(8.5916, 2.5)`。视觉侧只读复核结果：

- passage 与 recognition 各 1074 条，序号缺口和重复 header stamp 均为 0，
  最大发布间隔分别为 0.200、0.233 s。
- gate/1 共 20 个唯一 visible stamp，最长连续 10，错侧 0，最大中心误差 7.16 cm。
- 56.161/56.361/56.561 s 在正常搜索点 4 连续三帧看到
  `(8.56, 2.50, 1.00)`，与相机/位姿时差不超过 24/18 ms；56.600 s 完成中心提交。
- 对 35–58 s 同图、同 CameraInfo、同位姿回放，116 个时隙中正确 14、错侧 0；
  102 次原始评分低于 0.52，但搜索截断、漏回调、漏发布和输入缺失均为 0，
  回调 P95/最大为 104.0/169.4 ms。

该架次没有触发联合修复新增的
`Gate 1 stable sighting redirects observation to lane ...` 分支，PASS 来自既有
正常搜索点的三帧确认。因此它证明 combined 版本无回归，不能单独作为途中门道
提示分支的端到端生效证据。

原始包：[seed2-pr114-pass-raw-camera-20261205.bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-raw-camera-20261205.bag)，
SHA-256 `f490edf57d092fa464c1b039045afab7d7852f5619e670308f76a21656b3c5bf`。

逐帧审计与回放附件：[seed2-pr114-pass-visual-audit-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-visual-audit-20261205.tar.gz)，
SHA-256 `9e765d8e0831059c1249dc6cf669c25195b3d0b2f44006bddf0ae29b5590bd3e`。

### QR/PAD 误报

同一 seed 42、55.0–62.3 s、37 个图像/位姿时隙的实际 ROS 节点对照：

- 错误 `pad:doubao`：33 → 0。
- `qr:doubao`：20 → 20。
- 两版均处理 37/37 输入，无发布缺口和 200 ms 以上回调。

证据：[issue84-pr88-paired-node-20261205.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/issue84-pr88-paired-node-20261205.tar.gz)，SHA-256 `5193b27491033bfc7bbc3a9ec131851f54b815cfb5047703c1654a663427ee17`。

### PAD 近边连续跟踪

实际 ROS 节点使用 seed 2026 的同一 15 个 5 Hz 时隙：

| 版本 | `pad:pangu` | 最长连续 | 回调中位/P95/最大 | 发布 |
| --- | ---: | ---: | ---: | ---: |
| 主线 | 2/15 | 2 | 55.0 / 73.7 / 73.7 ms | 15/15 |
| PR #95 | 8/15 | 8 | 49.3 / 86.4 / 86.4 ms | 15/15 |

证据：[issue95-pad-continuity-seed2026-20261205-final.tar.gz](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/issue95-pad-continuity-seed2026-20261205-final.tar.gz)，SHA-256 `11ca67b94381f1b6c78ed925c352c50e6880c50d465fe4eafe71625a2693492f`。

## 历史集成复核与风险

- **历史集成候选 `cdda418` 已完成三 seed 通过。** seed 42/7/2026 分别识别
  `doubao/qianwen/pangu`，均完成两门、匹配 PAD 和 `DONE`。
- **首门位置搜索已由集成侧实现。** 默认 launch 在两个高度上覆盖
  y=1.5/2.5/3.5 m 六个门道航点；视觉仍只输出相机可见的真实检测，不读取真值。
- 早期 `cb197bd` 在 seed 7 的固定观测点曾连续 274 个周期看不到门心，这推动集成侧增加
  双高度、三车道搜索；历史候选 `cdda418` 的 seed 7 已完成整机闭环。
- 三 seed 的详细状态、落点与几何碰撞复核见[集成验收记录](../../mission_control/docs/validation.md)。
- 第二门候选存在少量 200–273 ms 回调，但测试中没有造成发布缺口。后续若目标机 CPU 更慢，应增加搜索预算或降低候选数，并以新回放证明不会牺牲正确侧检出。

## 答辩素材

### 具体工作

1. 完成 QR 三类内容、图片三类类别、两道门和方环的 5 Hz ROS 视觉输出。
2. 用真实相机图像、CameraInfo、MAVROS 位姿和 Gazebo 真值建立同输入对照，分别统计原始低分、实际处理、发布缺口、错侧和连续可见性。
3. 修复二维码被误识别为 PAD、图像边界裁切框给出错误地面中心、第二门近地裁切、PAD 进入近边后的连续跟踪。
4. 将原始 bag、裁剪回放输入、逐时隙 JSON、脚本和 SHA-256 发布到 GitHub Release。

### 方案实现

1. QR 先做解码；YOLO 只接收允许的三个 PAD 类别。QR 中心落在 PAD 框内时 FPN/YOLO 结果无效。
2. 门环使用名义地图几何和当前图像边缘重投影评分。位姿误差通过有界的高度、滚转、俯仰和航向假设补偿。
3. 历史中心只用于限定搜索范围，必须有新图像和当前帧证据才能 `visible=true`。
4. PAD 边界跟踪只延续当前仍在画面中、类别一致且地图中心连贯的裁切框，不把旧结果冒充新检测。
5. 每个候选版都在同一 ROS 节点、同一输入时序和独立布局负例上对照，避免只看离线单帧。

### 代码拆解

- `scripts/vision_node.py`：订阅输入、时间戳/位姿保鲜、QR 与 PAD 候选融合、5 Hz 发布。
- `scripts/detectors/qr.py`：二维码解码与类别过滤。
- `scripts/detectors/pad.py`：ONNX 结果包装、裁切框判断和受限连续性。
- `scripts/detectors/passage.py`：两道门、方环、联合重投影、误报拒斥和连续性状态。
- `scripts/qr_geometry.py`：像素到地面和四元数/相机坐标转换。
- `launch/pad.launch`、`launch/passage.launch`：topic、模型和时序参数。
- `test/`：检测器、几何、ROS 节点、真实 ONNX 与门环负例。

### 学习体会

1. 视觉问题首先要区分“模型没有识别”和“目标根本没有像素”。门外时扩大搜索阈值只会增加误报。
2. 线上 5 Hz 节点必须用实际选中的图像和位姿统计；独立离线逐帧结果不能替代 ROS 发布链。
3. 裁切框不是一律可用或一律不可用。首次定位拒绝它，连续跟踪可在严格锚点、重叠、地图跳变和时间窗约束下使用当前图像。
4. 跨 seed 需要把布局随机范围视为搜索问题，不能用某一次成功架次的 world 坐标充当通用默认值。
5. 数据只有发布到 GitHub 并核对 SHA-256 后，才算能跨 VM、跨小组复核。
