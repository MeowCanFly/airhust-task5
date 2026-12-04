# 第五关最终验收报告

> 验收日期：2026-12-05
>
> 实现与三 seed 验证提交：`cdda418`
>
> 最终交付：squash 合入后的 `main` 最新提交
>
> 环境：Ubuntu 20.04、ROS Noetic、PX4 SITL、Gazebo Classic 11、`DISPLAY=:0`
>
> 方式：逐轮启动单个 Gazebo，记录 rosbag，任务结束后再启动下一 seed

## 1. 结论

基础任务主线通过：

```text
INIT -> TAKEOFF -> HOVER_3S -> CROSS_OBSTACLES
     -> GATE_ALIGN -> GATE_CROSS
     -> GATE_ALIGN -> GATE_CROSS
     -> QR_INSPECT -> PAD_SEARCH -> PAD_APPROACH -> LAND -> DONE
```

seed 42、7、2026 均为 `DONE`。二维码分别是 `doubao`、`qianwen`、`pangu`，
三轮均落到对应图片。门加环双项加分流程未启用。

## 2. 构建与测试

| 项 | 结果 |
| --- | --- |
| `catkin_make -j2` | 通过 |
| `catkin_make run_tests` | 通过 |
| `catkin_test_results` | 258 tests，0 errors，0 failures，0 skipped |
| mission_control 状态机 | 47/47 |
| mission_control 启动契约 | 6/6 |
| 随机 seed 选择 | 2/2 |
| 避障 APF / 节点 / 自检 | 44/44、66/66、26/26 |
| 避障布局回归 | 100 布局 × 5 航线 = 500/500 |
| 视觉纯 Python 检测与几何 | 30/30 |
| `pad-yolo26n.onnx` SHA-256 | `6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9` |

## 3. 三 seed 结果

| seed | QR | ROS 完成时刻 | 落点水平误差 | 柱体最小几何净空 | 门墙碰撞采样 |
| ---: | --- | ---: | ---: | ---: | ---: |
| 42 | `doubao` | 67.751 s | 0.145 m | 0.597 m | 0 |
| 7 | `qianwen` | 90.202 s | 0.221 m | 0.703 m | 0 |
| 2026 | `pangu` | 75.701 s | 0.117 m | 0.677 m | 0 |

“几何净空”和“门墙碰撞采样”使用同一控制语义的前序验证包 `b0dbd29` 中的
`/gazebo/model_states` 离线计算；最终 `cdda418` 只增加 SAFE_HOLD 恢复窗口和更低穿越限速，
最终三 seed 的状态日志另行保存在下列证据目录：
柱体按半径 0.1 m、高 1.5 m，Iris 按 0.47 m 方形平面和 0.11 m 高度包络，
门墙按 `spawn_random.py` 的 box 尺寸计算。这些真值不进入生产控制链。

## 4. LAYOUT

以下为日志关键数值（为 Markdown 阅读压缩空白，数值未改）：

```text
seed=42 pillars=[(-4.3596,-2.8394),(-8.4112,-3.5138),(-7.2215,-2.8848),(-3.8042,-4.6998),(-8.1659,-1.3992),(-7.3966,-3.8806),(-5.6855,-2.0171),(-5.2287,-5.0723)] doors=[(-0.8886689318343196,2),(2.0,1)] ring=(-0.39,-5.08) qr=doubao pads={'qianwen':-2.0,'doubao':-4.0,'pangu':-6.0}
seed=7 pillars=[(-7.0501,-1.3087),(-4.3712,-1.7868),(-4.0104,-3.6103),(-8.4127,-4.9867),(-6.0735,-3.4496),(-5.1996,-4.8885),(-6.9281,-4.9296),(-7.1617,-3.3002)] doors=[(-0.052134639390936766,1),(2.0,0)] ring=(-0.82,-4.44) qr=qianwen pads={'qianwen':-2.0,'doubao':-4.0,'pangu':-6.0}
seed=2026 pillars=[(-3.9895,-2.7579),(-4.6461,-4.9216),(-8.2633,-1.7733),(-7.3467,-3.6621),(-5.7303,-1.2005),(-5.7742,-5.012),(-5.2858,-2.8421),(-6.4505,-3.1978)] doors=[(-0.6805155016294439,2),(2.0,0)] ring=(1.21,-3.87) qr=pangu pads={'doubao':-2.0,'qianwen':-4.0,'pangu':-6.0}
```

VM 证据目录：

```text
/home/airhust/airhust_data/eval/cert-seed42-20261205-063957/
/home/airhust/airhust_data/eval/cert-seed7-20261205-064312/
/home/airhust/airhust_data/eval/cert-seed2026-20261205-064726/
```

每目录包含 `roslaunch.log`、`telemetry.bag`、`rosbag-info.txt` 和
`state-summary.txt`。

## 5. 复现

```bash
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash --extend
ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt
catkin_make -j2
source devel/setup.bash --extend
export DISPLAY=:0

roslaunch mission_control bringup.launch seed:=42 gui:=false interactive:=false
# 确认 gzserver/PX4/roslaunch 全部退出后，再依次替换 seed 为 7、2026。
```

不传 `seed` 时，`bringup.launch` 默认使用 `-1`，从系统随机源选择并记录新的正整数 seed。
显式传非负 seed 时布局可复现。

## 6. 边界与限制

- 三 seed 是本次提交的内部验收矩阵，不是任务书规定的统计上限，也不是所有布局的统计证明；
  `#12` 的 10-seed 扩展验收仍未完成，后续扩展必须使用新提交证据。
- 门加环双项加分未实现，`RETURN_CORRIDOR` 明确禁用。
- 碰撞为 Gazebo 模型真值离线几何复核，提交评测时仍以评测方碰撞规则为准。
- 标准 VM 的 PX4、Livox ROS1 underlay 和视觉 Python 依赖是外部前置条件，详见
  `evaluation-readiness.md`。
