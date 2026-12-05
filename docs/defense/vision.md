# 视觉答辩摘要

> 完整零基础代码手册：[perception_vision 答辩与代码讲解手册](../../src/perception_vision/docs/defense-guide.md)
>
> 最终验收归档：[final-handoff.md](../../src/perception_vision/docs/final-handoff.md)

## 1. 30 秒开场

> 我负责从下视图像中恢复二维码、三类地面图片、门和环的观测。二维码给出应找类别，PAD 模型给出对应图片候选；门环通过已知墙段和几何模板恢复可通行中心。视觉默认以 5 Hz 发布 map 系消息，任务控制负责搜索、对齐、穿越和状态机。

## 2. 输入和输出

### 输入

| Topic | 用途 |
| --- | --- |
| `/usb_cam/image_raw` | 30 Hz 下视图像 |
| `/usb_cam/camera_info` | `fx/fy/cx/cy` 和畸变 |
| `/mavros/local_position/pose` | 把像素射线投到 map 地面 |

### 输出

| Topic | 内容 |
| --- | --- |
| `/vision/recognitions` | `qr:<类别>`、`pad:<类别>` 和 map 位置 |
| `/vision/passage_targets` | `gate/1`、`gate/2`、`ring/1`、中心、可见性、置信度 |

视觉不发布 goal/setpoint，不决定什么时候穿越或降落。没有识别时发布有效空数组；曾看到但本帧失锁的门环保留上次中心并 `visible=false`。

## 3. 一张图如何变成地图位置

```text
像素 (u,v)
 -> 减主点、除焦距
 -> 相机光学系射线
 -> 相机安装旋转和平移
 -> 机体 base_link
 -> MAVROS map 位姿四元数
 -> map 射线
 -> 与已知地面高度相交
 -> map (x,y,z)
```

相机光学系 `x` 向右、`y` 向下、`z` 向前。`map` 是 `z` 向上。没有 CameraInfo 或位姿就无法正确投影。

### 心算例子

飞机 map 位置 `(10,2.5,2.0)`，相机在机体下方 0.1 m，正对地面，主点射线竖直向下，与 `z=0` 相交，得到 `(10,2.5,0)`。

## 4. QR 和 PAD

### QR

- pyzbar 优先解码，失败后尝试 OpenCV；
- 只接受 `doubao/qianwen/pangu`；
- 四个角点均值作为像素中心；
- 任务层要求相同类别连续 3 个不同图像周期。

### PAD

- YOLO26n ONNX 输出类别、置信度和 bbox；
- bbox 中心通过 CameraInfo/位姿投到地面；
- bbox 包含已解码 QR 中心时直接丢弃；
- 同标签保留最高分结果；
- 任务层还要求类别匹配和候选区。

### 近边连续性

完整框先建立同类轨迹。贴边框只在：

- 新图像；
- 距最后完整框 ≤1.3 s；
- 最多 8 个图像周期；
- 置信度 ≥0.80；
- IoU ≥0.20；
- 投影中心距完整框 map 锚点 ≤0.35 m；

时做受限续接，避免落地前裁切导致目标突然消失。

## 5. 门和环

### 基本思想

场地门的三个 lane、墙厚和环尺寸已知。代码把候选三维结构投到图像，检查预测边缘是否与画面真实边缘重合。

```text
候选中心
 -> 投影墙底边/开口/下梁/支腿
 -> Canny 真实边缘
 -> 距离变换和采样评分
 -> 选择最高分并检查 margin
 -> 拒绝假门/错侧
 -> PassageTarget
```

### 防错侧

门不仅看墙边，还检查开口中是否有横贯墙段。最终 #113 把这个 gap-spanning wall guard 扩展到 gate/1 和 gate/2。

### 近门补检

近平面时墙段可能移出画面。补检：

- 从墙内缘/地面角恢复几何；
- 检查开口净空；
- 在受限高度和姿态假设中重投影；
- 仍要求当前画面有证据。

历史输出来自哪个模型/补检分支，要结合原图和代码确认，不能只看一帧分数。

### 方环

支腿补检把图像转成地面俯视，寻找成对的支腿接地点；常规模板和支腿路径有各自证据约束。

## 6. 时间和 frame

### 图像时效

- 图像和 pose 默认 0.5 s 超时；
- 门环选与图像时间最近的 pose，两 stamp 差 ≤0.10 s；
- 识别输出使用图像 stamp；
- 门环发布器用计划处理周期时间；
- 重复/时间回退不能增加连续可见计数。

### 为什么不能只看“已经收到”

30 Hz 回调可能排队。视觉每 0.2 s 计划处理一次并取最新能配对的数据，真实是否掉帧要分别看：

- 计划时隙；
- 实际回调；
- 实际处理；
- 两路发布；
- 处理耗时。

## 7. 代码入口

| 文件 | 先看什么 |
| --- | --- |
| `scripts/vision_node.py` | `VisionNode.__init__()`、三个回调、`process()`、`publish_passages()` |
| `scripts/detectors/qr.py` | `QRDetector.detect()`、pyzbar/OpenCV fallback |
| `scripts/detectors/pad.py` | `PadDetector.detect()`、`PadTrackFilter.accept()` |
| `scripts/qr_geometry.py` | `pixel_to_map()`、`pixel_to_ground()` |
| `scripts/detectors/passage.py` | `PassageDetector.detect()`、`gate_scores()`、`_gate_gap_has_wall()` |
| `scripts/detectors/middle_gate.py` | 中门四内端点拟合 |
| `scripts/detectors/ring_feet.py` | 方环支腿地面补检 |

完整参数、算法和逐函数顺序见包内手册。

## 8. 最终证据

### 包内

- #113 Noetic 构建通过，视觉 38/38；
- 门检测独立 rostest 通过；
- 真实 ONNX 推理测试通过；
- PAD 模型测试集 mAP50 0.995、mAP50–95 0.993273；
- seed 2026 gate/2 同输入回放错侧 5→0，正确帧保持 32；
- 候选回调 P95 73.4 ms、最大 127.4 ms，≥200 ms 0。

### #113 seed2026 原图整机

- 88.451 s DONE；
- gate1 102 个唯一 visible stamp，错侧 0；
- gate2 47 个唯一 visible stamp，最长连续 38，错侧 0；
- 两路视觉各 441 条，序号缺口 0，重复 stamp 0；
- 最大水平中心误差约 12 cm。

### seed2 首门原图

- 92.851 s DONE；
- 1074 条两路视觉，序号缺口 0，重复 stamp 0；
- gate1 20 个唯一 visible stamp，最长连续 10，错侧 0；
- 56.161/56.361/56.561 s 在搜索点 4 三帧锁存；
- 图像/位姿时差 ≤24/17 ms；
- hint 未触发，PASS 来自正常搜索点。

### 最终三 seed

最终候选 `b8afaae` 的 seed 42/7/2026 两路视觉发布链审计均无序号缺口、重复 stamp 或发布缺口。具体门数量、hint 和状态证据见 `final-handoff.md` 与集成验证记录。

## 9. 失败边界

### near-plane 失锁

门平面非常近时可能看不全墙边。视觉如实输出 `visible=false`；任务控制只有在稳定锁存后，才允许一次固定距离、横向/高度受限的穿越。

### PAD 区外同名误报

视觉仍可能在非 PAD 阶段发出候选区外 `pad:*`。当前状态机在 PAD_SEARCH/APPROACH 中检查三个合法候选区，未接受这些结果。答辩时不要把视觉输出“有标签”说成“已经允许降落”。

### 原图与最小遥测

最小 telemetry 只能核对 topic、state、时间戳和中心，不能重跑检测器。要重跑视觉必须有：

- `/usb_cam/image_raw`；
- `/usb_cam/camera_info`；
- 对应 pose。

## 10. 十个答辩问答

### 1. 你们具体做了什么？

> 用下视图像、相机内参和飞机位姿，以 5 Hz 输出 map 系 QR、PAD、门和环观测。

### 2. 像素怎样变成米？

> 内参把像素变成射线，安装外参和 MAVROS 位姿把射线转到 map，再与已知地面求交。

### 3. 为什么检测不是只用一个神经网络？

> QR 适合解码，PAD 适合 CNN 检测；门/环有明确已知几何，投影模板比纯分类更能给通行中心并检查开口侧。

### 4. 如何避免 QR 被当作 PAD？

> 已解码 QR 中心落进 PAD bbox 时删除候选，任务层再做类别、候选区和时序复核。

### 5. 为什么视觉是 5 Hz 不是 30 Hz？

> 任务接口按 5 Hz 设计，每个周期取最新可配对图像；这样给处理留时间并减少重复消费。实际健康度另看 callback/publish 缺口和 P95。

### 6. 为什么门需要多帧？

> 单帧边缘或墙段可能误匹配。任务层要求当前门连续 3 个不同 image stamp 可见后才锁存。

### 7. 第二门错侧怎么修？

> 原先跨开口墙段保护主要保护首门。PR #113 扩展到两道门，seed2026 同输入错侧 5→0，原图复飞错侧 0。

### 8. 门贴近后看不见怎么办？

> 视觉不能编造。任务控制可在完整 XYZ 和稳定三帧后锁存中心，做一次有界穿越；视觉流失效或越窗仍停。

### 9. PAD 快出画面怎么办？

> 完整框建立同类轨迹，贴边框只做短时、高分、高 IoU、位置连续的受限续接。

### 10. 哪个证据最可靠？

> 同一图像和位姿的节点回放能证明检测差异；原图整机复飞能证明发布和任务消费；最小 telemetry 只能证明消息链，不能重跑检测。

## 11. 五分钟演示路线

| 时间 | 打开/讲解 |
| --- | --- |
| 0:00–0:45 | 模块链路图和输入输出 |
| 0:45–1:30 | `VisionNode.__init__()`、三个回调、`process()` |
| 1:30–2:25 | QR、PAD、QR/PAD 冲突过滤、地面投影 |
| 2:25–3:30 | `PassageDetector.detect()`、开口墙段 guard、near-gate 补检 |
| 3:30–4:30 | seed2026 错侧 5→0、原图整机错侧 0 |
| 4:30–5:00 | near-plane 和最小 telemetry 边界、状态机负责什么 |

## 12. 现场低风险命令

```bash
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
catkin_make run_tests_perception_vision
catkin_test_results build/test_results/perception_vision
rostest perception_vision passage_node.test
```

不现场启动第二 Gazebo。没有 ROS 时展示原图审计、Release SHA 和 topic 时序。

## 13. 必须记住

1. 视觉输出“看到什么”，不决定任务阶段。
2. 像素转 map 必须同时有 CameraInfo、安装参数和新鲜位姿。
3. QR/PAD 先做视觉冲突过滤，任务层再做类别、区域和时序确认。
4. 门检测检查开口侧、连续多帧和近门补检。
5. #113 后 seed2026 两门错侧 0。
6. near-plane 失锁由任务层的安全锁存/有界穿越处理，不是视觉无限给旧值。
