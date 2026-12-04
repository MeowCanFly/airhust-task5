# 第五关视觉模块最终交接与验收材料

本文档仅使用 Markdown 归档。任务书 PDF 只作为只读依据，本模块没有生成 Word 或 PDF 交付件。

## 当前基线

- 主线基线：`cb197bd22049a409557047d3ce3b07410bc0ec04`。
- 视觉分支：`docs/perception_vision-final-handoff`。
- 本文档所在分支只增加本报告；视觉实现已经通过独立 PR 合入主线。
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
- 所有第二门重试都要求新图像、正确中通道、地图中心范围和当前帧开口净空。
- 空白、遮挡、断流、无新图像、错侧、过期先验均不能直接输出当前有效目标。

### PAD 连续性

seed 2026 的 `pangu` 在 73.404–74.404 s 始终被 ONNX 以 0.963–0.972 的置信度检出，但包围框底部离开图像。PR #95 没有放宽首次定位，而是允许完整框建立的同类轨迹在上述硬时限内使用当前裁切框。

## 实际验证

### 全包测试

- 最新主线 `cb197bd` 在干净归档构建中：全工作区 **243 tests, 0 errors, 0 failures, 0 skipped**。
- PR #95 修改后的 `perception_vision`：**36 tests, 0 errors, 0 failures, 0 skipped**。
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

## 未解决风险

- **多 seed 验收仍按 1/3 记录。** seed 42 只有在 `4e5bef1` 的历史完整架次完成两门、QR、正确 PAD 和 DONE；这不是当前 `cb197bd` 的复飞结果。seed 7 和 seed 2026 尚未在当前最终主线完成。
- **首门观测位置搜索仍依赖集成侧。** 默认 `(8.05,2.50,1.60)` 是 seed 42 的一次标定值。当前随机布局的首门 x 范围为 map 8.5–9.5 m，lane 可为 y=1.5/2.5/3.5 m。默认点会同时出现 x 和 y 偏差。手动 x/y override 只能证明门出画原因，不能作为最终生产方案。
- 最新 `cb197bd` 默认 launch 的 seed 7 架次执行了 #96 的 ±60° 航向扫描和 #98 的观测点等待，但真值投影的 274 个 GATE_ALIGN 帧中门中心均为 0/274 可见，最多只有 3/8 角点擦入边缘，未达到连续 3 个不同图像的锁定条件。需要任务控制按已知首门搜索区域执行安全的位置搜索，或引入可验证的低置信粗定位；单纯扩大视觉阈值无法从无目标像素中恢复。
- 最新的完整 seed 42/7/2026 回归尚未全部到达 DONE。此前 seed 2026 到过 `PAD_APPROACH`，但第二门随机失锁；PR #95 已在同输入节点回放中修复后续图片连续性，仍需在包含位置搜索和 #96/#98 的最终默认 launch 上复飞。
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
