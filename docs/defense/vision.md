# 视觉答辩指南

负责人口径：@Citrate657，负责视觉方向，同时参与共享消息与接口协调；“总负责人”身份不改变视觉模块的技术边界。

## 1. 30 秒开场

> 视觉模块把下视图像变成任务可用的观测：二维码和三类图片输出 `RecognitionResultArray`，门和方环输出 `PassageTargetArray`。图片分类使用随仓库发布的 YOLO26n ONNX，二维码使用 pyzbar 优先、OpenCV 回退，门环使用“地图候选几何 + 相机投影 + 图像边缘匹配”的确定性方法。视觉只报告当前能看见什么，不决定飞不飞、不发布 setpoint；无结果时发空数组，门环失锁则通过 `visible=false` 让任务层停止推进。

## 2. 具体负责的工作

| 工作 | 代码/历史证据 |
| --- | --- |
| 二维码识别与像素到地面 map 投影 | `detectors/qr.py`、`qr_geometry.py`；`f21060c` |
| 三类图片数据集、YOLOv8n/YOLO26n 对照和 ONNX 发布 | `training/pad/`、`models/README.md`；`9f9a5a7`、`3322fbc`、`9207e4a` |
| 门与方环中心检测 | `detectors/passage.py`、`middle_gate.py`、`ring_feet.py`；`c9fdd74` |
| 5 Hz ROS 节点与两路感知输出 | `vision_node.py`、`pad.launch`、`passage.launch` |
| 近门、裁切、QR/PAD 误报和边界跟踪修复 | #49–#56、#61–#67、#70、#77、#82、#88、#93、#95 对应 commits |
| 使用真实 ROS 节点复放同批图像和位姿 | #88 的 37/37 时隙对照，以及 seed 42 门 2 原包回放 |

视觉负责人参与接口定义，但最终运行时仍只通过 `docs/interfaces.md` 登记的两个视觉 topic 与集成通信，不跨包 import。

## 3. 输入、输出与集成边界

### 输入

| Topic | 用途 | 时效/约束 |
| --- | --- | --- |
| `/usb_cam/image_raw` | 640×480 BGR 下视图像 | 默认 `image_timeout=0.5 s` |
| `/usb_cam/camera_info` | `K` 内参，仿真名义 `fx=fy=385.360084`、`cx=320.5`、`cy=240.5` | 缺失时不输出 map 位置 |
| `/mavros/local_position/pose` | `map` 系无人机位姿 | 默认 `pose_timeout=0.5 s` |
| 相机外参参数 | `camera_translation=[0,0,-0.1]`、`camera_rpy=[0,1.5708,0]` | 下视相机光轴转换 |
| `passage_map_offset` | Gazebo 几何到 map 的名义平移 `[9.5,4.0,0.0]` | 门环候选几何用 |

### 输出

- `/vision/recognitions`：`RecognitionResultArray`，5 Hz；标签只允许 `qr:doubao`、`qr:qianwen`、`qr:pangu`、`pad:doubao`、`pad:qianwen`、`pad:pangu`。
- `/vision/passage_targets`：`PassageTargetArray`，5 Hz；门 `index=1/2`，环 `index=1`；`visible=false` 时 pose 只是历史估计，任务层不得继续穿越。

### 不负责

- 不执行状态切换，不决定 `GATE_ALIGN` 还是 `QR_INSPECT`。
- 不调用 MAVROS 服务，不发布 `PositionTarget`。
- 不读取 `/mission/qr_text`、Gazebo 模型真值或任务状态来“帮助识别”。
- 不在 `visible=false` 时伪造一个新的可见时间戳。

## 4. 方案原理

### 4.1 二维码与地面投影

`QRDetector.detect()` 先调用 `decode_qr()`：

1. 优先用 pyzbar 解 QR；只保留 `QRCODE` 且四角可见的结果。
2. pyzbar 无结果时使用 OpenCV `detectAndDecodeMulti`，旧版本回退到单码 API。
3. 四个角点求均值得到像素中心。

`pixel_to_map()` 完成针孔反投影：

1. 像素归一化为 optical ray：`[(u-cx)/fx, (v-cy)/fy, 1]`。
2. 用 `OPTICAL_TO_CAMERA` 把 ROS optical 轴换成下视相机轴。
3. 用无人机四元数和相机安装 RPY 得到 `map_from_optical`。
4. 求该射线与 `z=ground_z` 的交点，得到二维码或图片的 map 位置。

零四元数、非正焦距、射线不朝地面、交点在相机后方都会返回失败，而不是输出 `NaN`。

### 4.2 三类图片识别

`PadDetector` 调用 Ultralytics YOLO 加载 `models/pad-yolo26n.onnx`，输入 640，标签仅保留 `doubao/pangu/qianwen`。每类检测结果提供 bbox 中心和置信度。

两个关键工程措施：

- 节点启动时调用 `warmup()`，把首次 ONNX 推理从 5 Hz 定时回调中移出，避免第一帧严重超时。
- 框触碰图像边界时默认不做地面投影，因为裁切框中心会偏向可见部分，进而把地面位置拉错。

`PadTrackFilter` 允许“最近有一帧完整框”的受限边界延续：

- 最近完整框年龄不超过 `1.3 s`；
- 最多延长 8 个新图像周期；
- 裁切框置信度至少 `0.80`；
- 新旧框 IoU 至少 `0.20`；
- 当前位姿投影后的 map 中心相对上一完整框跳变不超过 `0.35 m`；
- 每个 image stamp 只接受一次。

该逻辑不是“永久沿用旧框”。任一条件不满足就拒绝；超过边界后重新发空结果。

### 4.3 门和环检测

门环不是 YOLO 类别，而是确定性几何模板。`PassageDetector` 根据任务书地图和随机范围预生成候选中心：

- 第一门 map x 约在 `8.38–9.62`，三车道 y 为 `3.5/2.5/1.5`；
- 第二门固定在 map x 约 `11.5`；
- 方环中心在 x/y 的随机范围内，中心高约 `1.2 m`。

对每个候选中心，把门墙底边、开口、方环下梁和支腿的 3D 模板投影到图像，再与 Canny 边缘距离场采样比较。分数由“可见模板的平均边缘支持”和“第二名候选的差距”共同决定。图像黑边、遮挡和被裁掉的墙角不能提供假边缘。

ID 不是靠外观分类，而是根据 map x 和车道位置确定：x 较小的门为 1，固定第二门为 2。这样同一个门在连续帧中不会因置信度变化互换 ID。

### 4.4 近门失锁与受限重检

下视相机越靠近门平面，door 的长边和墙角越容易出画。代码采用多层方法：

1. 全局候选模板正常检测；
2. 第二门接近段用有限姿态/高度假设重试；
3. 第一门穿越段用局部 yaw 候选反对错车道；
4. 找到前两帧一致的近门位置后，结合当前图像中的墙角重新确认；
5. 中门低位使用 `fit_middle_gate` 的双侧地面角；
6. 方环低位使用 `fit_ring_feet` 的地面接触支脚；
7. 重复 image stamp 不计第二次确认；
8. 黑屏/遮罩边界不能当成墙边或开口证据。

这是“候选空间 + 当前帧证据”的重检，不是拿历史 `visible=true` 续写结果。

### 4.5 QR/PAD 互相误报

YOLO 可能把二维码图案识别成某个图片类别，且裁切局部可能产生看似合法的图片框。节点采取三层保护：

- 若 PAD bbox 包含当前二维码中心，丢弃该 PAD；
- 框裁切到边界时，要求受限制的近帧跟踪条件；
- 任务层还要求图片中心落在三个候选点之一，并在降落前再次确认当前周期仍有匹配。

视觉侧不能单独解决最终落错，所以失败案例要由视觉和集成两侧共同说明。

## 5. 贴合真实函数的代码阅读路线

1. `src/perception_vision/scripts/vision_node.py:23` 的 `VisionNode.__init__`：看输入输出、条件加载和 warmup。
2. `vision_node.py:112` 的三个回调：它们只保存最新图像、标定和位姿。
3. `vision_node.py:173` 的 `process`：5 Hz 定时回调的总入口。
4. `vision_node.py:123` 的 `publish_passages`：图像与位姿时间差、历史目标、`visible` 语义。
5. `detectors/qr.py:26–74`：pyzbar、OpenCV multi、OpenCV single 的回退顺序。
6. `qr_geometry.py:44–89`：像素射线到地面的完整坐标链。
7. `detectors/pad.py:24–28`：为什么裁切框不能直接投影。
8. `detectors/pad.py:45–106`：边界跟踪的时间、置信度、IoU、map 位移约束。
9. `detectors/passage.py:108–293`：候选几何、正常检测、第二门重试、环检测的总流程。
10. `passage.py:657` 的 `gate_scores`、`passage.py:704` 的 `ring_scores`：模板分数和可见样本数。
11. `passage.py:405–557`：第一门接近/穿越恢复、第二门无锚重检。
12. `middle_gate.py`、`ring_feet.py`：低位或局部裁切时的专用几何补检。
13. `vision_node.py:252–290`：同标签最高置信度、空结果和异常收口。

代码阅读原则：先分清 `QRDetector`、`PadDetector`、`PassageDetector` 三条独立路径，再看它们在 `process` 中如何合并，不要把所有“视觉”都笼统说成 YOLO。

## 6. 关键失败案例与修复

| 现象 | 根因 | 修复 | 证据与边界 |
| --- | --- | --- | --- |
| OpenCV 在某些 Ubuntu 构建中解不出二维码 | 构建可能未链接 QUIRC | pyzbar 优先、OpenCV 回退 | 三类 QR 图片单元测试通过 |
| 初始 YOLO 推理卡住定时回调 | 首次加载/推理发生在第一帧回调内 | 启动时 warmup | 属于时序修复；真实 ROS 节点仍需依赖可用 |
| 图片框触边后 map 中心偏移 | 可见框中心不是完整图片中心 | 默认拒绝裁切框；受限跟踪只允许近帧完整框延续 | 多个裁剪边界单元测试 |
| 同一画面中 QR 被识别成 PAD，导致错误降落 | 类别模板外观相近 | PAD bbox 包含 QR 中心即丢弃 | seed 42 同批 ROS 节点回放 37/37；错误 `pad:doubao` 33→0，合法 QR 20 次不变 |
| 门在近平面出画，正常模板掉分 | 下视 FOV 和墙边长边被裁切 | 第二门姿态/高度重试、第一门局部 yaw、低位中门角点 | 历史 SITL：第一门门前 0.28–0.83 m 为 28/28；距平面 ≤0.12 m 为 0/22；这说明近平面仍未完全解决 |
| 第二门接近段中心前偏或错车道 | 模板边界和姿态误差 | 第二门独立参考 x、车道先验、反向姿态假设、连续两图一致 | 历史离线中心前偏从 12 cm 降到 2–8 cm；仍有 low/observation/cross 多套阈值 |
| 半黑画面把遮罩边缘当墙 | 黑边梯度被 Canny 当成真实边 | 暗区膨胀后清除边缘和开口证据 | `test_black_half_frame_cannot_supply_a_wall_edge_or_clear_gap` |
| 同图重复回调被当成两次确认 | image stamp 相同 | 连续确认要求不同 stamp | 第一门 yaw、第二门 approach/cross 测试均覆盖 |
| 门刚出界就继续使用旧中心 | `visible=false` 后仍保留 history | 数组保留历史 pose，却把 `visible=false`、confidence=0；任务层禁止继续 | `passage_node.py` 的 lost target 测试 |

## 7. 测试证据

### 当前可重复纯测试

2026-12-05 本机执行二维码、几何、PAD、边界跟踪、方环支脚和门环模板共 30 项离线测试，**30/30 通过**。其中包括：

- 三类 QR 文本；
- OpenCV 单码回退；
- 图像中心和视觉轴投影；
- 零四元数拒绝；
- YOLO 标签过滤和 bbox 中心；
- 裁切框跟踪的年龄、置信度、IoU、map 跳变；
- 方环必须有双地面接触；
- 黑边不提供墙证据；
- 门 1/门 2 多帧确认与错侧车道拒绝。

本次 Windows 环境未执行 ROS node integration 和 Gazebo。

### 模型证据

`models/README.md` 记录 YOLO26n ONNX：

- 文件大小 `9,853,987 B`；
- SHA-256 `6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9`；
- 独立测试集 precision `0.999355`、recall `1.000000`、mAP50 `0.995000`、mAP50-95 `0.993273`；
- VM CPU 4 张平均 `109.49 ms`，约每张 `27.37 ms`；
- 数据集为 Realscene 生成的 1,320/330/330 训练/验证/测试图片，带空地面负样本。

这些指标只说明该数据分布上的分类质量，不说明真实相机、强反光、污损图片或布局变化下的鲁棒性。

### 门环历史指标

- 110 帧仿真定位回放：56 个有效门、14 个有效环；水平误差最大值分别为 `2.2 cm`、`3.5 cm`；使用采样位姿，不含飞行定位误差。
- seed 42 SITL：第一门距平面 `0.28–0.83 m` 为 `28/28`；不超过 `0.12 m` 为 `0/22`；越过后恢复 `6/6`。
- 第二门放宽墙长边匹配到 10 px 后，同批回放 map `x=10.55–11.18 m` 有效 `47/53`；继续到门平面附近仅 `1/47`。

这组数据同时证明算法有效和近平面失败，应该主动讲，不应只报门定位 2–3 cm 的最优结果。

### seed 42 整机中的视觉

历史完整架次中识别到 `doubao`，最终落入 `pad_doubao`。同批 #88 节点回放覆盖 37/37 个图像和位姿时隙，错误 PAD `33→0`，QR `20` 次保持，未发现 200 ms 以上发布缺口。这比只看一张静态图更强，但仍然是选定时隙回放，不是新 seed 的整体飞行。

## 8. 现场演示方案

### 离线、安全且能讲清边界

```bash
catkin_make run_tests_perception_vision
catkin_test_results
roslaunch perception_vision pad.launch
rostopic echo /vision/recognitions
rostopic echo /vision/passage_targets
```

如果现场没有完整 Gazebo，可直接运行六个纯 Python 测试，并展示三张样本：

```bash
python src/perception_vision/test/test_qr_geometry.py
python src/perception_vision/test/test_pad_detector.py
python src/perception_vision/test/test_passage_detector.py
```

### 推荐展示顺序

1. 展示 `doubao.png`、`pad_doubao.png`、`passage_gate2_sitl.png`，说明三种视觉任务不是同一种算法。
2. 用 QR 测试说明解码与像素中心，用 `pixel_to_map` 测试说明 map 投影。
3. 用 `PadTrackFilter` 测试说明裁切框受限跟踪。
4. 用门环结果说明 `visible=false`：pose 可以保留，但不可继续飞。
5. 最后展示 37/37 时隙对照和近门 0/22 的限制，主动解释为什么任务层要暂停。

### 实时节点启动

```bash
roslaunch perception_vision passage.launch
roslaunch perception_vision pad.launch
```

两个入口的选择要说清：

- `passage.launch` 适合门环调试，可避免 YOLO 依赖和 CPU 干扰。
- `pad.launch` 同时跑 QR、PAD 和门环，是 bringup 使用的组合入口，但 CPU 负载更高。

## 9. 评委会追问与参考回答

| 问题 | 参考回答 | 易错点 |
| --- | --- | --- |
| 门和环是 YOLO 检测的吗？ | 不是。YOLO 只做三类图片；门环是几何候选投影和边缘模板匹配。 | 把“用了视觉模型”泛化到所有识别。 |
| 为什么不用一个网络直接检测全部目标？ | 任务目标形状、地图约束和标签可用；几何投影能直接给出 map 中心、ID 和可见性，样本少时更可解释。代价是依赖标定和近门模板覆盖。 | 不能声称几何法普遍优于学习法。 |
| 二维码为什么优先 pyzbar？ | 某些 OpenCV 构建可能没有 QR 解码后端；pyzbar 更稳定，OpenCV 作为回退。 | 忘记 `libzbar0` 系统依赖。 |
| 为什么同一个 label 每帧只保留一个？ | 接口定义每种标签最多一项，避免下游状态机重复计数；同类多框保留最高置信度。 | 说成过滤掉所有低置信度目标；其实是按 label 去重，检测阈值另有 `pad_confidence=0.5`。 |
| `visible=false` 时 pose 为什么还保留？ | 便于诊断和观察历史估计，接口明确其不可用于继续准确穿越；confidence 清零。 | 任务层错误沿用该 pose。 |
| 为什么 3 帧才能确认 QR/门？ | 单帧误检、重复回调或短暂遮挡会打断判定；要求不同图像时间戳可降低抖动。 | 把 3 帧说成 3 秒。 |
| 如何避免图片裁切导致错误 map？ | 完整框才做正常投影；裁切框需要最近完整框、高置信度、IoU、地图位移和最多 8 帧的联合约束。 | 把历史完整框直接复制成新检测。 |
| 门平面附近为什么分 0/22？ | 近距离时墙角/长边离开下视 FOV，模板可见样本不足；不能让历史目标冒充当前观测。 | 只答“模型不好”，没有说明几何/视野根因。 |
| 已知 map offset `[9.5,4,0]` 是否等于使用真值？ | 这是场地几何到 map 的坐标标定参数，用于生成候选；控制链仍不使用 Gazebo 动态真值，门中心必须由当前图像边缘支持。 | 把它和 `/gazebo/model_states` 混为一谈。 |
| 低置信度是否能直接认为无目标？ | 低于模型阈值的 PAD 不给下游；门环按模板分数和 competitor margin 判定，空结果仍以 5 Hz 发布。 | 使用上一帧成功结果补当前空结果。 |
| 为什么 passage 的 stamp 与 recognition 不完全一样？ | recognition 外层 stamp 使用图像 stamp；passage 当前代码外层使用处理时刻，再以图像最近位姿和 0.1 s skew 匹配。任务端以当前发布时效检查。这个时间语义不统一，是后续应校正的接口实现风险；不能把它说成完全符合契约。 | 被追问时间戳时仍声称两者都与图像严格一致。 |
| 视觉如何证明没有用二维码真值？ | 节点唯一读取参数 `~qr_text` 作为允许标签集合，不创建 `/mission/qr_text` 订阅；生产控制链也没有该订阅。 | 将测试断言 topic 与运行时输入混用。 |

## 10. 8–10 分钟讲解结构

| 时间 | 内容 |
| --- | --- |
| 0:00–0:35 | 一句话职责、两路输出、无结果/失锁语义 |
| 0:35–1:55 | 二维码解码、四角中心、针孔反投影、标定外参 |
| 1:55–3:20 | YOLO26n 模型、3 类 + 空地面、CPU warmup、裁切框跟踪 |
| 3:20–5:20 | 门环候选模板、边缘距离、ID、近门重试、方环支脚 |
| 5:20–6:45 | 三个失败案例：QR 被当 PAD、裁切框偏移、近门出画 |
| 6:45–8:10 | 30 项当前回归；模型指标；seed 42 回放和 0/22 近平面限制 |
| 8:10–9:10 | 现场为何演示 `passage.launch` 和 `pad.launch`，如何读两路 topic |
| 9:10–10:00 | 学习体会和“视觉不越界控制”的总结 |

## 11. 学习体会（基于代码事实，不虚构亲历）

可以从以下角度讲：

> 视觉模块让我认识到“识别正确”与“位姿可用”是两件事。二维码解出文本只完成标签判断，还要经过相机标定、无人机姿态、相机安装角和地面平面投影，才能成为任务层可用的 map 点。图片裁切框虽然还能分类，却不适合直接求中心，因此必须把检测置信度和几何可用性分开。门环更典型的经验是：算法在最佳距离能达到厘米级误差，不代表贴近平面仍有足够视野；一个诚实的设计应把 `visible=false` 传给下游并承认未知，而不是用历史位置继续飞。最后的边界意识是，YOLO、OpenCV 和几何模板各自解决不同问题，不能用一个“视觉准确率”概括整条链路。
