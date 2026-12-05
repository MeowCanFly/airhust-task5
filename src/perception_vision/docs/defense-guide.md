# 第五关视觉组答辩与代码讲解手册

第一次接触项目时，先读第 1–3 节，再打开第 4 节的入口函数逐段对照。答辩前用第 7 节互问，最后照第 8 节走一遍演示。这里的 PAD 指印有目标图片的降落点，二维码告诉任务控制应找哪一类图片。

## 1. 视觉在整机里的位置

```text
下视相机 ── 图像 Image + 标定 CameraInfo ─┐
PX4/MAVROS ────── 机体位姿 PoseStamped ───┤
                                         ▼
                                perception_vision
                 QR/PAD 类别和地面位置 ─┴─ 门/环 ID、中心和可见性
                                         ▼
                       mission_control 决定观察、对齐、穿越或降落
                                         ▼
                              规划、避障和飞控执行
```

ROS **topic** 是具名消息通道，**node** 是订阅或发布消息的进程。消息的 **stamp** 是时间戳，**frame_id** 表明坐标所属参考系。相机图像以像素量位置，MAVROS 的 `map` 以米量位置。仿真真值用于回飞后核对误差。视觉搜索范围来自场地的名义尺寸和随机区间，实际中心由当前画面匹配得到。观测点搜索、连续观测确认、目标消费和状态切换归任务控制。接口字段和超时约定见 [接口契约](../../../docs/interfaces.md)。

## 2. 一张图怎样变成 ROS 消息

| 步骤 | 输入和动作 | 输出或异常处理 |
| --- | --- | --- |
| 1. 收数据 | `/usb_cam/image_raw` 给像素，`/usb_cam/camera_info` 给内参矩阵 `K`，`/mavros/local_position/pose` 给机体位置和四元数。订阅回调更新缓存 | 门环另缓存最近 100 条 `map` 位姿 |
| 2. 选帧 | 默认每 0.2 s 进入一次 `process()`，读取当时最新图像、标定和位姿并用 CvBridge 转为 BGR | 图像或最新位姿超过 0.5 s、输入缺失或转换失败时，发布空识别和门环失锁状态。时效检查容许至多 0.2 s 的未来戳 |
| 3. 门环分支 | `publish_passages()` 取缓存中离图像时间最近的 `map` 位姿，要求它仍新鲜且两戳相差不超过 0.10 s，再运行门环检测 | `/vision/passage_targets` 发布 `PassageTargetArray`，数组头使用该周期的 ROS 时间。检测到的目标给 `visible=true` 和分数。历史 ID 当前未检出时保留上次中心、`visible=false`、置信度 0。启动后从未看到过的 ID 不出现在数组中 |
| 4. QR/PAD 分支 | QR 解码、PAD 推理、去除与二维码重叠的 PAD 框，再用最新机体位姿把中心投到地面 | `/vision/recognitions` 发布 `RecognitionResultArray`，有输入图像时使用图像 stamp。标签如 `qr:doubao`、`pad:pangu`，同标签只保留分数最高的结果，无有效候选时给空数组 |

两路输出的位置均在 `map`。门按地图 x 顺序分为 `gate/1` 和 `gate/2`，方环为 `ring/1`。门环候选记录用图像 stamp 比较新旧，某些补检和连续确认要求不同图像。门环发布戳由计时器赋值，因此核对独立图像时应同时查看 rosbag 中实际选中的图像。约 30 Hz 的相机由 5 Hz 节点按周期取样，判断掉帧应比较有效的计划处理时隙、实际进入回调、实际处理和两路发布。

## 3. 算法图解

### 相机模型与坐标变换

把针孔相机想成一根细管。像素告诉你细管朝哪里，飞机的位姿告诉你把细管拿到了哪里、转向何方。二维码和 PAD 视为贴在已知平面的目标，细管射线和地面相交的位置就是地图中心估计。

```text
像素 (u,v) ──减主点、除焦距──► 光学系射线 ((u-cx)/fx, (v-cy)/fy, 1)
    ──光学轴转换──► Gazebo 相机系 ──相机安装 RPY──► 机体系 base_link
    ──MAVROS 四元数旋转──► map 方向
相机原点 = 机体 map 位置 + 旋转后的相机安装平移
map 射线和 z=ground_z 平面相交 ──► 目标 (x,y,z)
```

`fx/fy` 是像素单位的焦距，`cx/cy` 是光轴落在图像上的主点。光学系 x 向右、y 向下、z 向前，Gazebo 相机沿自身 +x 看。RPY 是滚转、俯仰、偏航，按弧度表示。四元数在这里编码机体朝向。若射线朝上、近乎平行地面或交点在相机后面，函数返回无交点。定位误差可能来自安装角、机体位姿、相机时间配对或目标所在高度。门环的模板匹配把这个过程反着用，从候选三维点投回像素，检查预测的结构有没有出现在画面上。

可以用一道心算题检查这个过程。水平飞行时，若地图中的机体位置是 `(10, 2.5, 2.0)`，相机在机体下方 0.1 m，且正对地面，位于主点的像素在光学系中的射线是 `(0, 0, 1)`。转到地图系后它竖直向下，从 `(10, 2.5, 1.9)` 向下打到 `z=0`，得到 `(10, 2.5, 0)`。

### QR 与 PAD

- **QR** · 像读一张印着文字的卡片。pyzbar 优先解码，得不到结果时让 OpenCV 尝试多码或单码。检测返回 UTF-8 内容和四角像素，节点取四角均值作为中心，白名单只接受 `doubao`、`qianwen`、`pangu`。识别结果的 1.0 是代码为成功解码写入的值。
- **PAD** · YOLO26n ONNX 从当前图像给出类别、置信度和矩形框 `[left, top, right, bottom]`。框中心用来估计地图位置。如果框包含任一已解码 QR 的中心，节点先拒绝该 PAD 框。这样既保留二维码文字，又避免把二维码上的图案当成降落图片。
- **靠近时的裁切** · 一张完整框先建立同类轨迹。以后贴边框必须来自更新的图像，离最后完整框至多 1.3 s，最多延长 8 个图像周期，当前置信度至少 0.80，与上一框 IoU 至少 0.20，当前投影距离最近完整框的地图锚点至多 0.35 m。IoU 是两框交集面积除以并集面积。输出用这次图像投影，完整框到来才更新地图锚点。

YOLO 是训练好的目标检测模型。ONNX 是导出后的模型文件格式，让 VM 可以加载权重直接推理。想追溯图片从哪里来、如何训练和比较模型，从 [PAD 训练流程](../training/pad/README.md) 读起。

### 两道门与方环

1. **画候选** · 在名义场地网格列出可能中心。门在左、中、右三个门道分别产生墙底边及开口模板。方环的模板包括下梁和支腿。每个候选的三维结构用当前位姿投到图像上。
2. **找证据** · Canny 找明显亮度变化。距离变换让每个像素保存到最近边缘的距离。预测的线贴近真实边缘才有高分，画面外或深度无效的采样点缺少证据。黑色遮挡边界在门检测中会被遮罩。
3. **拒绝假门** · 主路径要求最佳分数至少 0.52、相对竞争位置至少领先 0.10。两侧门还检查开口中间有没有横贯墙段。记住同一门在近期两个不同图像上的一致门道，后续匹配保留这个门道，以减少穿过门后被地面边缘带到另一侧。检测到图像时间回退时清理门道锁和相关历史。
4. **近门补检** · 墙段可能跑到画面外，名义姿态也可能让几像素的误差变成低分。中门补检从两侧墙轮廓取四个内端点，用已知开口宽度、墙厚拟合并检查残差。侧门检查墙段分布和开口净空。第二门还在有限的高度和姿态假设中重新投影。补检仍需要当前画面的证据。
5. **方环补检** · 常规模板证据弱时，另一条路径把图像转成地面俯视，找两只支腿的接地点。支腿成对、间距和位置合理、得分领先才输出中心。方环中心默认在地面上 1.2 m，门通过中心默认 1.0 m。方环检测证据见现有回放和单测。

## 4. 源码地图和调用顺序

| 文件 | 打开后先看什么 |
| --- | --- |
| [vision_node.py](../scripts/vision_node.py) | `main()` 初始化 ROS → `VisionNode.__init__()` 建订阅和定时器 → 三个订阅回调存数据 → `process()` 检查时效、转图、调用 `publish_passages()` → QR/PAD 检测、融合和识别发布 |
| [qr.py](../scripts/detectors/qr.py) | `QRDetector.detect()` → `decode_qr()` → pyzbar 或 OpenCV，`QRDetection.center` 取四角均值 |
| [pad.py](../scripts/detectors/pad.py) | `PadDetector.warmup()` 预热 → `detect()` 包装 ONNX 输出为 `PadDetection` → 节点排除重叠 QR、投影 → `PadTrackFilter.accept()` 检查 `PadTrack` 的完整框锚点与裁切条件 |
| [qr_geometry.py](../scripts/qr_geometry.py) | `pixel_to_map()` 用 `quaternion_to_matrix()` 与 `rpy_to_matrix()` 得到相机地图位姿 → `pixel_to_ground()` 求交点。光学轴转换是 `OPTICAL_TO_CAMERA` |
| [passage.py](../scripts/detectors/passage.py) | `PassageDetector.detect()` 建边缘距离图 → `gate_scores()`、`gate_score_margin()`、`_gate_gap_has_wall()` → 必要时走姿态重试或近门补检 → `ring_scores()` 或支腿补检 → 返回 `PassageDetection` |
| [middle_gate.py](../scripts/detectors/middle_gate.py) | `fit_middle_gate()` → `_wall_endpoints()`，轮廓找四角，地面反投影后拟合已知几何 |
| [ring_feet.py](../scripts/detectors/ring_feet.py) | `fit_ring_feet()` → `_ground_view()` → `_foot_pair()`，俯视重采样后找双接地点 |
| [detectors/__init__.py](../scripts/detectors/__init__.py) | 声明 Python 包，节点直接导入需要的检测器 |
| [launch/](../launch/) · [CMakeLists.txt](../CMakeLists.txt) · [package.xml](../package.xml) | launch 配置参数，CMake 注册节点、安装文件和测试，包清单声明 ROS 依赖 |
| [test/](../test/) · [models/](../models/) · [training/pad/](../training/pad/) | 测试放图像样本、单元测试及 ROS 测试。模型目录记录已发布权重。训练目录存数据准备、训练、导出、对照推理、测速和配置，飞行用已导出的 ONNX |

## 5. ROS 参数速查

这里的 `~` 表示节点私有参数。下表写读取参数时的代码默认值，并注明 launch 覆盖。命令行的 `name:=value` 只适用于该 launch 已声明的参数。例如 `pad.launch` 的 `confidence:=0.6` 写入节点私参 `~pad_confidence`。

| 私参 | 默认 | 修改会影响什么 |
| --- | --- | --- |
| `image_topic` / `camera_info_topic` / `pose_topic` | `/usb_cam/image_raw` / `/usb_cam/camera_info` / `/mavros/local_position/pose` | 改输入源时校对标定、坐标系和时钟 |
| `result_topic` / `passage_topic` | `/vision/recognitions` / `/vision/passage_targets` | 改名时下游订阅也要接到对应频道 |
| `process_rate` | 5.0 Hz | 越高样本越密、CPU 越忙，标准接口按 5 Hz |
| `image_timeout` / `pose_timeout` | 各 0.5 s | 越宽越可能接受旧数据，越窄越容易因时间抖动进入空输出 |
| `qr_text` | `[doubao, qianwen, pangu]` | 改变可发布的 QR 内容，须与任务控制和 PAD 类别匹配 |
| `ground_z` | 0.0 m | 改变 QR/PAD 射线的交面，斜射时会移动估计的 x/y |
| `camera_translation` / `camera_rpy` | `[0.0, 0.0, -0.1]` m / `[0.0, 1.5708, 0.0]` rad | 相机在机体中的安装位置与朝向，填错会影响所有地图中心 |
| `pad_enabled` | `false`，`pad.launch` 开启 | 开启会加载并预热 YOLO |
| `pad_model_path` | 空，`pad.launch` 设为 `models/pad-yolo26n.onnx` | 决定权重和类别映射。开启 PAD 时路径须可读 |
| `pad_confidence` | 0.50 | 提高减少低分候选，也可能丢掉远处或部分遮挡的图案 |
| `pad_device` / `pad_imgsz` | `cpu` / 640 | 设备决定推理后端。尺寸更高通常更慢，当前发布模型按 640 输入验收 |
| `pad_track_age` / `pad_track_max_frames` | 1.3 s / 8 | 延长任一限制只在另一条件也满足时起效。过宽可能让偏移框延续过久 |
| `pad_track_min_confidence` / `pad_track_min_iou` | 0.80 / 0.20 | 提高会让贴边续接更严。降低会接入更多相似度不足的候选 |
| `pad_track_max_center_jump` | 0.35 m | 放宽允许贴边框距完整框地图锚点偏得更远 |
| `passage_enabled` | `false`，`pad.launch`、`passage.launch` 默认开启 | 开启门环检测和对应发布器 |
| `passage_map_offset` | `[9.5, 4.0, 0.0]` m | 校准仿真场地到 MAVROS map 的名义平移。错设会把模板搜索区整体挪走 |
| `gate_center_height` | 1.0 m | 改变门目标输出高度，须和穿越逻辑约定一致 |
| `passage_pose_skew` | 0.10 s | 门环图像到最近位姿的最大允许差值，放宽会增加运动中的投影误差 |

`qr.launch` 只运行 QR。 `pad.launch` 默认同时运行 QR、PAD、门环。 `passage.launch` 开门环且沿用 QR 分支，适合无需加载 YOLO 的调试。门主路径的评分阈值和姿态假设在 `passage.py` 内，以源码为准。

## 6. 验证结果与故障定位

seed 是仿真随机种子，用来复现一种场地布局。SITL 指飞控程序在仿真环境里运行。rosbag 记录 ROS 消息及其时间，适合重跑同一段输入。回放表里的 P95 表示约 95% 的回调在这个时间内完成。

| 证据范围 | 可以引用的结果 |
| --- | --- |
| 视觉包自动测试 | #113 版本 Noetic 构建通过，38 个视觉测试通过，涵盖几何、门道、黑遮挡、断流、真实 ONNX 等 |
| PAD 模型独立测试集 | mAP50 为 0.995，mAP50–95 为 0.993273。mAP 衡量测试集中检测框与目标标注的匹配，属于模型测试集指标 |
| seed 42 同输入 QR/PAD 回放 | 37 个实际节点时隙中，二维码被认作 PAD 的次数由 33 降到 0，正确 QR 保持 20 次 |
| seed 2026 同输入 PAD 近边回放 | 15 个时隙内，`pad:pangu` 由 2 帧增至 8 帧，最长连续由 2 增至 8，两版均发布 15 次 |
| seed 2026 同输入第二门回放 | 126 个时隙内错侧由 5 降到 0，正确帧均为 32。候选回调 P95 73.4 ms、最大 127.4 ms，搜索截断和 ≥200 ms 回调均为 0 |
| seed 2026 原图整机复飞 | #113 候选在 88.451 s 到 DONE。第二门 47 个唯一可见周期，最长连续 38，错侧 0，最大水平误差 12.0 cm，已审计两路发布 |
| seed 2 原图和首门复核 | #114 联合候选在 92.851 s 到 DONE。首门 20 个唯一可见周期，最长连续 10，错侧 0。56.161、56.361、56.561 s 在正常搜索点连续确认 |
| 主线整机边界 | #114 候选 `b8afaae` 验证核心 seed 42、7、2026 到 DONE。seed 42 在 30.85 s 实际触发途中门道提示。原图证据和只含消息时序的最小遥测应分别引用 |

逐项口径、SHA-256 和 Release 链接见 [视觉验收归档](final-handoff.md)、[模型发布记录](../models/README.md)、[#11 首门提示复核](https://github.com/MeowCanFly/airhust-task5/issues/11#issuecomment-7433419357)、[#13 第二门复核](https://github.com/MeowCanFly/airhust-task5/issues/13#issuecomment-7433105221) 和 [集成验收记录](../../mission_control/docs/validation.md)。原始相机包可复跑检测。最小遥测可核对状态和发布时序。

演示备料可以先取 [seed 2026 第二门原图和回放证据](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/pr113-seed2026-evidence-20261205.tar.gz) 与 [seed 2 首门原图 bag](https://github.com/MeowCanFly/airhust-task5/releases/download/m2-sim-data-v1/seed2-pr114-pass-raw-camera-20261205.bag)，下载后按验收归档核对 SHA-256。

| 看到的现象 | 优先检查的原因 |
| --- | --- |
| 门或环接近后失锁 | 下视相机在门平面附近看不全墙边。先核对原图、相机朝向、距离和高度，再判断是否适合补检。方环近环心高度易失锁，已有证据以采样和检测测试为主 |
| 门框看起来对，地图中心却偏 | 检查图像与位姿时间差、map 原点、外参。侧墙被裁切时还要看开口里是否有墙 |
| YOLO 分数很高，PAD 没发布 | 查框是否贴边，是否包含已解码 QR，投影是否有效，贴边轨迹是否通过完整框锚点和时限 |
| 空图、黑遮挡或相机断流 | 空图没有结构，遮挡边缘不能给门打分。断流超过时限后，识别为空，已知门环标记失锁 |
| 认为第二门掉帧 | 分别查原始分数低于阈值、某条搜索路径是否截断、回调是否超过 200 ms，以及是否实际漏回调、漏处理或漏发布。超过周期的耗时与实际发布缺口要单独量 |

## 7. 十道答辩问答

1. **你们具体做了什么？** 我们把下视图像和飞机位姿变成带地图位置的二维码、图片、门和环消息，默认 5 Hz 给任务控制。
2. **二维码、图片分别起什么作用？** 二维码给出应找的类别，图片检测给出这类降落点的位置，任务控制决定最后接近哪里。
3. **只有一个像素，怎么知道地图坐标？** 用相机内参把它变成射线，按相机安装角和飞机姿态转到地图坐标，再与已知地面高度相交。
4. **门环为什么能用几何识别？** 场地结构尺寸已知。我们把候选墙边、下梁和支腿投到图像上，检查它们和实际边缘是否重合，再选择证据充分的中心。
5. **如何避免把侧墙当作门？** 检查候选开口是否被连续墙段填满。近期两张不同图像确认同一门道后，用这个门道约束后续匹配。
6. **为什么会把二维码认成 PAD？** 图案相似时 YOLO 可能给二维码一个类别。我们先解码，发现 QR 中心落进 PAD 框就去掉这个 PAD 候选。
7. **快落地时 PAD 被裁切怎么办？** 先靠完整框建立同类轨迹。贴边后仅对新的高分、重叠且地图位置连贯的框短时续接。
8. **为什么相机约 30 Hz，结果只有 5 Hz？** 定时器按任务接口取当时最新图像。5 Hz 给单周期留出约 200 ms，是否掉帧要看实际处理和发布缺口。
9. **视觉失锁怎么告诉下游？** QR/PAD 发布空数组。曾经看到的门环保留上次中心，明确标记 `visible=false` 和分数 0，供任务控制判断时效。
10. **哪个数据最能证明第二门修复有效？** 同一组种子 2026 图像、标定和位姿下，正确帧保持 32，错侧由 5 降到 0。原图整机复飞另外确认最长 38 个周期连续可见。

## 8. 五分钟讲稿与演示路线

| 时间 | 讲稿 | 现场打开 |
| --- | --- | --- |
| 0:00–0:45 | 我负责从下视相机找四类目标。相机给图片和内参，MAVROS 给飞机的位置和朝向。节点每秒发布五次，控制组拿这些消息决定对齐、过门和降落。 | 第 1 节链路图和 `VisionNode.__init__()` |
| 0:45–1:30 | 图像回调只存最新帧，定时器核对时间并把 ROS 图像转成 OpenCV 图像。门环从缓存挑最近位姿，再检查两戳相差是否在 0.10 秒以内。 | `process()` 到 `publish_passages()` |
| 1:30–2:25 | 二维码读文字，YOLO 找对应图片的框。若二维码中心落入图片框，丢掉该框。像素只给方向，投影相当于拿着相机位置的一根射线找地面交点。 | `qr.py` → `PadTrackFilter.accept()` → `pixel_to_ground()` |
| 2:25–3:30 | 门环把三维候选画回图像，与真实边缘比较。截断墙段可能像另一侧开口，加上开口净空检查，再限制已经确认的门道。只靠历史无法让本帧继续可见。 | `PassageDetector.detect()` → `_gate_gap_has_wall()`，展示 `test/data/passage_gate2_sitl.png` |
| 3:30–4:30 | 我们把完全相同的图像和位姿喂给两版节点，种子 2026 的第二门错侧从五次降到零，正确帧数相同。空画面、遮挡和输入超时也有测试。过门和落点再由整机证据确认。 | `test_second_gate_cannot_switch_side_after_approach_history` 与第 6 节 |
| 4:30–5:00 | 最大收获是先用原图确认画面里有没有目标，再检查时效、配对、评分和发布。把这几层分开，我们才知道该修视觉，还是由集成改观察位置。 | 两路 topic 定义和 Release 证据 |

现场有 ROS Noetic 工作区时，可以用测试自带的图像和 mock publisher 演示，打开预先录好的画面作对照。以下命令在已配置依赖的工作区根目录执行。

```bash
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
catkin_make run_tests_perception_vision
catkin_test_results build/test_results/perception_vision
# 单独演示门环检测与图像超时后 visible=false
rostest perception_vision passage_node.test
```

[门环 ROS 测试](../test/passage_node.py) 会发布固定图像、标定和位姿，接收门环消息后停止喂图，检查历史目标转为失锁。现场若只有录包，先用 `rosbag info` 确认有没有原图、标定和位姿，再用 `rostopic echo` 检查发布内容与时间戳。
