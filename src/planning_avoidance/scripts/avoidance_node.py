#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""planning_avoidance 节点：人工势场避障，唯一 setpoint 流（接口契约 v1）。

接口严格按 docs/interfaces.md（本包不修改该文件与 mission_msgs）：
  订阅  /pointcloud/obstacles        mission_msgs/ObstacleArray   10 Hz
  订阅  /mission/goal                geometry_msgs/PoseStamped    latch，事件触发
  订阅  /mission/state               std_msgs/String              latch，1 Hz 重复
  订阅  /mavros/local_position/pose  geometry_msgs/PoseStamped
  订阅  /mavros/state                mavros_msgs/State
  发布  /mavros/setpoint_raw/local   mavros_msgs/PositionTarget   ≥20 Hz 持续

责任边界（契约 §6/§7）：
  - 本节点是 /mavros/setpoint_raw/local 的唯一发布者。
  - set_mode / arming / land 全部由 mission_control 调用，本节点**不调用任何
    mavros 服务**，只保证 OFFBOARD 请求前 setpoint 流已持续稳定。
  - 场地边界与静态墙体由本包参数配置（契约 §6），x 范围按
    docs/task-breakdown.md §3.1 区域划分，y 范围按上游 SDF 墙中心换算，见 README。
  - 不修改感知目标、不决定任务阶段；阶段由 /mission/state 告知。

安全行为（契约 §5）：
  - 没有位姿不发指令；位姿超时 0.5 s → 保持最后位置。
  - 任务状态缺失/超时 2.0 s → 保持当前位置；未知状态名 → 保持。
  - SAFE_HOLD / ABORT / DONE / LAND → 原地保持。
  - CROSS_OBSTACLES 中障碍数据缺失、超时 0.5 s 或 valid=false → 立即安全悬停；
    valid=true 且空列表在无近邻历史时是正常结果（没有柱子），照常飞；曾出现
    近邻后只在 ~near_obstacle_memory 内做本包内部控制安全记忆。
  - /mission/goal 锁存，不因发布时间旧而失效，只有新目标才替换。
  - GATE_CROSS / RING_CROSS 等精确通过状态降速（~low_speed_states）。
  - 只在 GATE_ALIGN / RING_ALIGN 的观测点 reached 后做有界偏航扫描；
    新目标、离开 reached、状态切换或安全保持会立即停止扫描。
"""

import math
import os
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from std_msgs.msg import String

from mission_msgs.msg import ObstacleArray

# apf_core.py 与本脚本同目录。catkin_install_python 在 devel 空间生成中继脚本：
# 中继把源码 exec 进独立 context，__file__ 仍是源码路径；install 空间是普通拷贝。
# 两种情况都按 __file__ 所在目录找 apf_core.py（详见 CMakeLists 注释）。
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)
try:
    from apf_core import (ApfController, ApfParams, Bounds, Obstacle,  # noqa: E402
                          Wall)
except ImportError as exc:  # pragma: no cover - 只在装坏时触发
    raise ImportError(
        "import apf_core 失败（应与 avoidance_node.py 同目录，实际找的是 %s）：%s"
        % (_SCRIPT_DIR, exc))

# 契约 §4 的合法状态名；未列出的状态一律保持位置
KNOWN_STATES = frozenset([
    "INIT", "TAKEOFF", "HOVER_3S", "CROSS_OBSTACLES",
    "GATE_ALIGN", "GATE_CROSS", "RING_ALIGN", "RING_CROSS",
    "RETURN_CORRIDOR", "QR_INSPECT", "PAD_SEARCH", "PAD_APPROACH",
    "LAND", "DONE", "SAFE_HOLD", "ABORT",
])
# 这些状态下原地保持，不追目标（降落/终止由 mission_control 负责）
HOLD_STATES = frozenset(["SAFE_HOLD", "ABORT", "DONE", "LAND"])
# 只有该阶段强制要求障碍数据新鲜且 valid
OBSTACLE_REQUIRED_STATES = frozenset(["CROSS_OBSTACLES"])
# 只有这两个对准状态在观测点 reached 时允许做有界偏航搜索。
# GATE_CROSS/RING_CROSS 必须继续严格冻结航向，避免穿越中扫动导致失锁。
OBSERVATION_SCAN_STATES = frozenset(["GATE_ALIGN", "RING_ALIGN"])

DEFAULT_OBSTACLES_TOPIC = "/pointcloud/obstacles"
DEFAULT_GOAL_TOPIC = "/mission/goal"
DEFAULT_STATE_TOPIC = "/mission/state"
DEFAULT_POSE_TOPIC = "/mavros/local_position/pose"
DEFAULT_MAVROS_STATE_TOPIC = "/mavros/state"
DEFAULT_SETPOINT_TOPIC = "/mavros/setpoint_raw/local"

# 静态墙体默认值（map 系）：x 范围与留口按 docs/task-breakdown.md §3.1 区域划分，
# y 范围按上游 SDF 实际墙中心换算（PR #36 评审同步）：
#   避障区↔跳关通道隔墙：SDF 中心 world y=-6.1、厚 0.2 → map y[-2.2,-2.0]，x 0.5~6.5
#   穿环区↔跳关通道隔墙：同上，x 7.5~11.5（过渡区 x 11.5~12.5 留口）
#   穿门区↔穿环区隔墙：SDF 中心 world y=-3 → map y[0.9,1.1]，x 7.5~11.5
# 格式 "xmin,xmax,ymin,ymax[,zmin,zmax]"，分号分隔；墙高默认 0~2 m。
DEFAULT_WALLS = ("0.5,6.5,-2.2,-2.0,0,2;"
                 "7.5,11.5,-2.2,-2.0,0,2;"
                 "7.5,11.5,0.9,1.1,0,2")
# 场地边界（map 系）：x -0.5~16.5，y -4~4（task-breakdown §3.1）
DEFAULT_BOUNDS = "-0.5,16.5,-4.0,4.0"


def _load_apf_params():
    """从 rospy 私参读势场参数，缺省值见 ApfParams。"""
    p = ApfParams()
    for name in ("k_att", "att_max", "v_max", "vz_max", "k_pz",
                 "rho0", "eta", "rep_max", "k_tan", "tan_band", "tan_align",
                 "z_margin", "reach_tol", "reach_tol_z", "body_half_width",
                 "near_stop_surface", "near_slow_surface", "near_stop_speed",
                 "min_surface",
                 "stuck_time", "stuck_eps", "escape_time", "escape_gain",
                 "escape_rep_scale", "bounds_gain", "bounds_max",
                 "wall_slide_gain", "rep_goal_decay"):
        setattr(p, name, float(rospy.get_param("~" + name, getattr(p, name))))
    return p


def _parse_walls(text):
    walls = []
    for chunk in str(text).split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        try:
            parts = [float(v) for v in chunk.split(",")]
        except ValueError:
            rospy.logwarn("忽略无法解析的墙体参数: %s", chunk)
            continue
        if len(parts) == 4:
            parts += [0.0, 2.0]
        if len(parts) != 6:
            rospy.logwarn("忽略无法解析的墙体参数: %s", chunk)
            continue
        xmin, xmax, ymin, ymax, zmin, zmax = parts
        if xmin >= xmax or ymin >= ymax or zmin >= zmax:
            rospy.logwarn("忽略非法墙体范围: %s", chunk)
            continue
        walls.append(Wall(xmin, xmax, ymin, ymax, zmin, zmax))
    return walls


def _parse_bounds(text, margin):
    try:
        parts = [float(v) for v in str(text).split(",")]
    except ValueError:
        rospy.logwarn("非法场地边界参数 %s，禁用边界力", text)
        return None
    if len(parts) != 4 or parts[0] >= parts[1] or parts[2] >= parts[3]:
        rospy.logwarn("非法场地边界参数 %s，禁用边界力", text)
        return None
    return Bounds(parts[0], parts[1], parts[2], parts[3], margin)


def _normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _msg_stamp(msg):
    """消息时间：header.stamp 有效则用它，否则用接收时刻（均为 ROS 时间）。"""
    stamp = msg.header.stamp
    if stamp is not None and stamp.to_sec() > 0.0:
        return stamp
    return rospy.Time.now()


class AvoidanceNode(object):

    def __init__(self):
        self._params = _load_apf_params()
        self._ctrl = ApfController(self._params)

        # 话题参数化（契约 §8：一律 launch arg / ROS 参数，禁止硬编码）
        self._obstacles_topic = rospy.get_param(
            "~obstacles_topic", DEFAULT_OBSTACLES_TOPIC)
        self._goal_topic = rospy.get_param("~goal_topic", DEFAULT_GOAL_TOPIC)
        self._state_topic = rospy.get_param("~state_topic", DEFAULT_STATE_TOPIC)
        self._pose_topic = rospy.get_param("~pose_topic", DEFAULT_POSE_TOPIC)
        self._mavros_state_topic = rospy.get_param(
            "~mavros_state_topic", DEFAULT_MAVROS_STATE_TOPIC)
        self._setpoint_topic = rospy.get_param(
            "~setpoint_topic", DEFAULT_SETPOINT_TOPIC)

        # 输出与安全
        self._rate = float(rospy.get_param("~setpoint_rate", 30.0))
        if self._rate < 20.0:
            rospy.logwarn("~setpoint_rate=%.1f < 20 Hz（契约要求），抬到 20 Hz",
                          self._rate)
            self._rate = 20.0
        self._lead_time = float(rospy.get_param("~lead_time", 0.35))
        self._min_z = float(rospy.get_param("~min_z", 0.3))
        self._max_z = float(rospy.get_param("~max_z", 1.8))
        self._pose_timeout = float(rospy.get_param("~pose_timeout", 0.5))
        self._obstacle_timeout = float(rospy.get_param("~obstacle_timeout", 0.5))
        self._near_obstacle_memory = float(
            rospy.get_param("~near_obstacle_memory", 0.35))
        if self._near_obstacle_memory < 0.0:
            rospy.logwarn("~near_obstacle_memory < 0，按 0 处理")
            self._near_obstacle_memory = 0.0
        if self._near_obstacle_memory > self._obstacle_timeout:
            rospy.logwarn(
                "~near_obstacle_memory=%.2f > ~obstacle_timeout=%.2f，"
                "记忆窗口限制到输入超时", self._near_obstacle_memory,
                self._obstacle_timeout)
            self._near_obstacle_memory = self._obstacle_timeout
        self._state_timeout = float(rospy.get_param("~state_timeout", 2.0))
        self._low_v_max = float(rospy.get_param("~low_v_max", 0.3))
        self._low_speed_states = frozenset(
            s.strip() for s in str(rospy.get_param(
                "~low_speed_states", "GATE_CROSS,RING_CROSS")).split(",")
            if s.strip())
        # 精确穿越阶段偏航冻结（#13）：这些状态下不追"当前位→目标"方位角，
        # 而是保持进入该状态时的航向，避免转机头把下视相机视野转掉导致门/环失锁。
        self._precise_yaw_states = frozenset(
            s.strip() for s in str(rospy.get_param(
                "~precise_yaw_states",
                "GATE_ALIGN,GATE_CROSS,RING_ALIGN,RING_CROSS")).split(",")
            if s.strip())
        self._cross_yaw_states = frozenset(
            s.strip() for s in str(rospy.get_param(
                "~cross_yaw_states", "GATE_CROSS,RING_CROSS")).split(",")
            if s.strip())
        self._cross_yaw = float(rospy.get_param("~cross_yaw", 0.0))
        # 导航中距目标水平距离小于该值时冻结偏航为当前航向：
        # 近目标时方位角对小位移极敏感（会摆出 +145° 这类大角度），不再追。
        self._yaw_freeze_dist = float(rospy.get_param("~yaw_freeze_dist", 0.6))
        # 到达门/环观测点后做有界机头扫描，为下视相机提供物理视野。
        # 默认从冻结中心航向开始正向扫，三角形轨迹到达 ±limit 后反向。
        self._observation_scan_limit_deg = float(rospy.get_param(
            "~align_yaw_scan_limit_deg", 60.0))
        self._observation_scan_rate_deg = float(rospy.get_param(
            "~align_yaw_scan_rate_deg", 20.0))
        if self._observation_scan_limit_deg < 0.0:
            rospy.logwarn("~align_yaw_scan_limit_deg < 0，按 0 处理")
            self._observation_scan_limit_deg = 0.0
        if self._observation_scan_limit_deg > 180.0:
            rospy.logwarn("~align_yaw_scan_limit_deg > 180，限制到 180")
            self._observation_scan_limit_deg = 180.0
        if self._observation_scan_rate_deg < 0.0:
            rospy.logwarn("~align_yaw_scan_rate_deg < 0，按 0 处理")
            self._observation_scan_rate_deg = 0.0
        self._observation_scan_limit = math.radians(
            self._observation_scan_limit_deg)
        self._observation_scan_rate = math.radians(
            self._observation_scan_rate_deg)
        # SAFE_HOLD 预测锚定 + 锚点闩锁（#108）：抑制入场带速过冲与跨周期累积走锚。
        # 锚点 = 当前位姿 + 速度×刹车时间（水平偏移钳位）；同 goal 重入恢复首个锚点。
        self._hold_predict_time = float(rospy.get_param("~hold_predict_time", 0.3))
        self._hold_predict_max = float(rospy.get_param("~hold_predict_max", 0.4))
        self._hold_latch_radius = float(rospy.get_param("~hold_latch_radius", 1.0))
        if self._hold_predict_time < 0.0:
            rospy.logwarn("~hold_predict_time < 0，按 0 处理")
            self._hold_predict_time = 0.0
        if self._hold_predict_max < 0.0:
            rospy.logwarn("~hold_predict_max < 0，按 0 处理")
            self._hold_predict_max = 0.0
        if self._hold_latch_radius < 0.0:
            rospy.logwarn("~hold_latch_radius < 0，按 0 处理")
            self._hold_latch_radius = 0.0
        # 输出统一 map(ENU)：MAVROS local_cb 对非 BODY 帧一律做 ENU→NED
        # （mavros 1.20.1 setpoint_raw.cpp L181-189），本节点不得预转换，
        # 否则双重转换导致横轴/高度错误（PR #36 评审结论，不提供 ned 选项）。

        # 场地边界与静态墙体（契约 §6 由本包参数负责）
        self._walls = _parse_walls(rospy.get_param("~walls", DEFAULT_WALLS))
        self._bounds_margin = float(rospy.get_param("~bounds_margin", 0.3))
        self._bounds = _parse_bounds(
            rospy.get_param("~bounds", DEFAULT_BOUNDS), self._bounds_margin)
        self._hard_margin = float(rospy.get_param("~bounds_hard_margin", 0.05))

        # 状态
        self._pose = None            # (x, y, z)
        self._pose_stamp = None
        self._yaw = 0.0
        self._goal = None            # (x, y, z)，锁存目标，不因时间旧失效
        self._obstacles = []
        self._obstacles_valid = False
        self._obstacles_stamp = None
        self._near_obstacle_memory_items = []
        self._near_obstacle_memory_stamp = None
        self._mission_state = None
        self._state_stamp = None
        self._fcu_connected = True   # 未收到 /mavros/state 前不阻塞
        self._last_tick = None
        self._stream_since = None
        self._hover_reason = None
        self._frozen_yaw = None      # 精确阶段进入时冻结的航向
        self._hover_anchor = None    # 悬停锚点 (x,y,z)，进入保持时冻结
        self._hover_anchor_yaw = 0.0
        self._observation_scan_active = False
        self._observation_scan_center_yaw = None
        self._observation_scan_elapsed = 0.0
        self._scan_block_until_leave = False
        self._last_cmd_reached = False
        # 速度估计（#108）：pose 差分低通，供 SAFE_HOLD 预测锚定。
        self._vel = (0.0, 0.0, 0.0)
        self._vel_pose = None
        self._vel_stamp = None
        # 锚点闩锁（#108）：跨 GATE_CROSS↔SAFE_HOLD 重入保留首个锚点，goal 变化清除。
        self._hold_latch_anchor = None
        self._hold_latch_yaw = 0.0
        self._hold_latch_goal = None

        self._pub = rospy.Publisher(self._setpoint_topic, PositionTarget,
                                    queue_size=1)
        rospy.Subscriber(self._pose_topic, PoseStamped, self._on_pose,
                         queue_size=1)
        rospy.Subscriber(self._obstacles_topic, ObstacleArray,
                         self._on_obstacles, queue_size=1)
        rospy.Subscriber(self._goal_topic, PoseStamped, self._on_goal,
                         queue_size=1)
        rospy.Subscriber(self._state_topic, String, self._on_state,
                         queue_size=1)
        rospy.Subscriber(self._mavros_state_topic, State, self._on_mavros_state,
                         queue_size=1)

        self._timer = rospy.Timer(rospy.Duration(1.0 / self._rate),
                                  self._on_timer)

        rospy.loginfo("planning_avoidance 启动：rate=%.0f Hz, v_max=%.2f m/s, "
                      "low_v_max=%.2f m/s, rho0=%.2f m, "
                      "near_stop=%.2f m, memory=%.2f s, "
                      "scan=±%.0f°@%.0f°/s, 墙体 %d 段",
                      self._rate, self._params.v_max, self._low_v_max,
                      self._params.rho0, self._params.near_stop_surface,
                      self._near_obstacle_memory,
                      self._observation_scan_limit_deg,
                      self._observation_scan_rate_deg, len(self._walls))

    # ------------------------------------------------------------------ 回调

    def _on_pose(self, msg):
        pos = msg.pose.position
        new_pose = (pos.x, pos.y, pos.z)
        stamp = _msg_stamp(msg)
        # 速度估计（#108）：pose 差分 + 一阶低通，供 SAFE_HOLD 预测锚定。
        if self._vel_pose is not None and self._vel_stamp is not None:
            dt = (stamp - self._vel_stamp).to_sec()
            if 0.005 < dt < 0.5:
                alpha = 0.3
                self._vel = tuple(
                    alpha * (new_pose[i] - self._vel_pose[i]) / dt
                    + (1.0 - alpha) * self._vel[i] for i in range(3))
        self._vel_pose = new_pose
        self._vel_stamp = stamp
        self._pose = new_pose
        self._pose_stamp = stamp
        q = msg.pose.orientation
        # 平面运动假设：RP 很小，直接取 yaw
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_obstacles(self, msg):
        self._obstacles_valid = bool(msg.valid)
        self._obstacles_stamp = _msg_stamp(msg)
        if not msg.valid:
            # 契约 §3.1：valid=false 时内容必须忽略
            self._obstacles = []
            return
        obstacles = []
        for ob in msg.obstacles:
            if ob.radius <= 0.0 or ob.height <= 0.0:
                continue
            obstacles.append(Obstacle(ob.center.x, ob.center.y, ob.center.z,
                                      ob.radius, ob.height))
        self._obstacles = obstacles
        self._remember_near_obstacles(obstacles)

    def _on_goal(self, msg):
        goal = msg.pose.position
        new_goal = (goal.x, goal.y, goal.z)
        changed = self._goal is None or new_goal != self._goal
        if changed:
            # 新目标必须立即取消当前扫描；若新目标仍在 reached 容差内，
            # 也不能沿用旧扫描相位，直到机体真正离开 reached。
            self._stop_observation_scan()
            self._scan_block_until_leave = self._last_cmd_reached
        self._goal = new_goal
        self._ctrl.reset()
        self._hover_reason = None
        self._hover_anchor = None
        # 锚点闩锁 episode 匹配（#108 修复）：mission_control 越窗/恢复会重发
        # goal=当前位姿（force bump goal_version），新 goal 距闩锁锚点 ≤
        # hold_latch_radius 视为同一 passage episode，保留闩锁止累积走锚；
        # 仅当新目标远离锚点（换 passage）才清除。
        if (self._hold_latch_anchor is not None
                and math.hypot(new_goal[0] - self._hold_latch_anchor[0],
                               new_goal[1] - self._hold_latch_anchor[1])
                > self._hold_latch_radius):
            self._hold_latch_anchor = None
            self._hold_latch_goal = None
        rospy.loginfo("收到新目标 (%.2f, %.2f, %.2f)", goal.x, goal.y, goal.z)

    def _on_state(self, msg):
        state = str(msg.data)
        if state != self._mission_state:
            rospy.loginfo("任务状态: %s -> %s", self._mission_state, state)
            self._ctrl.reset()
            self._hover_reason = None
            self._hover_anchor = None
            self._frozen_yaw = None
            self._stop_observation_scan()
            self._scan_block_until_leave = False
            self._last_cmd_reached = False
            if state not in OBSTACLE_REQUIRED_STATES:
                self._near_obstacle_memory_items = []
                self._near_obstacle_memory_stamp = None
            if state not in KNOWN_STATES:
                rospy.logwarn("未知任务状态 %s（契约 §4 未登记），保持位置", state)
        self._mission_state = state
        self._state_stamp = rospy.Time.now()

    def _on_mavros_state(self, msg):
        if self._fcu_connected and not msg.connected:
            rospy.logwarn("FCU 断连，保持位置等待恢复")
        self._fcu_connected = bool(msg.connected)

    # ------------------------------------------------------------------ 主循环

    def _on_timer(self, _event):
        now = rospy.Time.now()

        # 没有位姿：无法构造有效 setpoint，宁可不发
        if self._pose is None:
            rospy.logwarn_throttle(5.0, "等待 %s 的位姿，暂不发 setpoint",
                                   self._pose_topic)
            return

        if self._last_tick is None:
            dt = 1.0 / self._rate
        else:
            dt = (now - self._last_tick).to_sec()
            if not (0.0 < dt <= 0.5):
                dt = 1.0 / self._rate
        self._last_tick = now

        pos = self._pose

        # 位姿超时（契约 §5：0.5 s）→ 保持最后位置
        if (now - self._pose_stamp).to_sec() > self._pose_timeout:
            self._publish_hover(pos, now, "位姿超时")
            return

        # 任务状态缺失/超时（契约 §5：2.0 s）→ 保持当前位置
        state = self._mission_state
        if state is None or (now - self._state_stamp).to_sec() > self._state_timeout:
            self._publish_hover(pos, now, "无有效任务状态")
            return
        if state in HOLD_STATES or state not in KNOWN_STATES:
            self._publish_hover(pos, now, "状态 %s 保持" % state)
            return
        if not self._fcu_connected:
            self._publish_hover(pos, now, "FCU 断连")
            return
        if self._goal is None:
            self._publish_hover(pos, now, "无目标")
            return

        # 障碍输入：CROSS_OBSTACLES 强制新鲜且 valid；其他阶段有则用、无则忽略
        obstacles = self._usable_obstacles(now, state)
        if obstacles is None:
            self._publish_hover(pos, now, "障碍输入失效")
            return

        speed_limit = (self._low_v_max if state in self._low_speed_states
                       else None)
        cmd = self._ctrl.step(pos, self._goal, obstacles, dt,
                              walls=self._walls, bounds=self._bounds,
                              speed_limit=speed_limit)
        self._last_cmd_reached = bool(cmd.reached)
        if not cmd.reached:
            self._scan_block_until_leave = False
        if cmd.reached:
            if (state in OBSERVATION_SCAN_STATES
                    and not self._scan_block_until_leave
                    and self._observation_scan_limit > 1e-9
                    and self._observation_scan_rate > 1e-9):
                center_yaw = self._nav_yaw(pos, state)
                scan_yaw = self._publish_observation_scan(
                    pos, now, dt, center_yaw)
                rospy.loginfo_throttle(
                    2.0, "观测航向扫描[%s]: offset=%+.1f°, yaw=%+.1f°",
                    state,
                    math.degrees(_normalize_angle(scan_yaw - center_yaw)),
                    math.degrees(scan_yaw))
                return
            hold_yaw = self._nav_yaw(pos, state) if state in self._precise_yaw_states else None
            self._publish_hover(pos, now, "已到目标点", yaw_override=hold_yaw)
            rospy.loginfo_throttle(2.0, "到达目标点 (%.2f, %.2f, %.2f)",
                                   self._goal[0], self._goal[1], self._goal[2])
            return

        self._hover_reason = None
        self._hover_anchor = None
        self._stop_observation_scan()
        pos_sp = (pos[0] + cmd.vx * self._lead_time,
                  pos[1] + cmd.vy * self._lead_time,
                  pos[2] + cmd.vz * self._lead_time)
        pos_sp = self._clamp_setpoint(pos_sp)
        yaw = self._nav_yaw(pos, state)
        self._publish(pos_sp, (cmd.vx, cmd.vy, cmd.vz), yaw, now)

        rospy.loginfo_throttle(
            2.0, "APF[%s]: dist=%.2f m, nearest=%.2f m, v=(%.2f, %.2f), escape=%s",
            state, cmd.distance, cmd.nearest_surface, cmd.vx, cmd.vy,
            cmd.escape_active)

    # ------------------------------------------------------------------ 输入筛选

    def _usable_obstacles(self, now, state):
        """返回本步可用的柱子列表；None 表示必须悬停。

        契约 §3.1/§5：
          - CROSS_OBSTACLES：数据缺失、超时或 valid=false → None（立即悬停）
          - 其他阶段：障碍数据失效时忽略柱子（返回 []），墙体与边界仍生效
          - CROSS_OBSTACLES 有效空列表：无近邻历史立即按正常空结果处理；
            近邻记忆未过期时并入最近近邻，仅作为内部控制安全层
        """
        fresh = (self._obstacles_stamp is not None
                 and (now - self._obstacles_stamp).to_sec() <= self._obstacle_timeout)
        usable = fresh and self._obstacles_valid
        if state in OBSTACLE_REQUIRED_STATES and not usable:
            return None
        if state not in OBSTACLE_REQUIRED_STATES or not usable:
            return self._obstacles if usable else []

        current_near = self._near_obstacles_at_pose(self._obstacles)
        if current_near:
            return self._obstacles
        remembered = self._recent_near_obstacles(now)
        if remembered:
            rospy.logwarn_throttle(
                1.0, "valid=true 空列表/近邻缺失，沿用最近近距柱 %.2f s",
                self._near_obstacle_memory)
            return list(self._obstacles) + remembered
        return self._obstacles

    def _remember_near_obstacles(self, obstacles):
        """在 CROSS_OBSTACLES 中记住满足近距阈值的真实观测。"""
        if self._mission_state not in OBSTACLE_REQUIRED_STATES:
            return
        near = self._near_obstacles_at_pose(obstacles)
        if not near:
            return
        self._near_obstacle_memory_items = near
        # 用接收时刻而非点云 header：消息自身延迟不应再吃掉短时安全窗口。
        self._near_obstacle_memory_stamp = rospy.Time.now()

    def _near_obstacles_at_pose(self, obstacles):
        """按当前位姿筛出机体包络进入慢速区的柱子。"""
        if self._pose is None:
            return []
        pos = self._pose
        z = pos[2]
        near = []
        for ob in obstacles:
            if z > ob.z + ob.height + self._params.z_margin:
                continue
            if z < ob.z - self._params.z_margin:
                continue
            surface = math.hypot(pos[0] - ob.x, pos[1] - ob.y) - ob.radius
            hull_clearance = max(
                0.0, surface - self._params.body_half_width)
            if hull_clearance <= self._params.near_slow_surface:
                near.append(ob)
        return near

    def _recent_near_obstacles(self, now):
        if self._near_obstacle_memory_stamp is None:
            return []
        age = (now - self._near_obstacle_memory_stamp).to_sec()
        if age < 0.0 or age > self._near_obstacle_memory:
            self._near_obstacle_memory_items = []
            self._near_obstacle_memory_stamp = None
            return []
        return list(self._near_obstacle_memory_items)

    def _clamp_setpoint(self, pos_sp):
        """导航 setpoint 限幅：高度 [min_z, max_z]，XY 夹在场地边界内。

        悬停不走这里（贴地等目标时不能被 min_z 夹成擅自起飞）。
        """
        x, y, z = pos_sp
        if self._max_z > 0.0 and z > self._max_z:
            z = self._max_z
        if self._min_z > 0.0 and z < self._min_z:
            z = self._min_z
        if self._bounds is not None:
            m = self._hard_margin
            x = min(max(x, self._bounds.xmin + m), self._bounds.xmax - m)
            y = min(max(y, self._bounds.ymin + m), self._bounds.ymax - m)
        return (x, y, z)

    # ------------------------------------------------------------------ 输出

    def _nav_yaw(self, pos, state):
        """导航偏航目标（#13 修复）。

        - 精确穿越阶段（~precise_yaw_states）：冻结进入该状态时的航向，
          不追方位角，避免转机头导致门/环失锁。
        - 近目标（水平距离 < ~yaw_freeze_dist）：方位角对小位移极敏感，
          保持当前航向，不再追。
        - 其余：朝向目标方位（原行为）。
        """
        if state in self._cross_yaw_states:
            return self._cross_yaw
        if state in self._precise_yaw_states:
            if self._frozen_yaw is None:
                self._frozen_yaw = self._yaw
            return self._frozen_yaw
        dx = self._goal[0] - pos[0]
        dy = self._goal[1] - pos[1]
        if math.hypot(dx, dy) < self._yaw_freeze_dist:
            return self._yaw
        return math.atan2(dy, dx)

    def _observation_scan_offset(self):
        """返回三角扫描相对中心航向的有界偏移，先正后负。"""
        limit = self._observation_scan_limit
        travel = self._observation_scan_rate * self._observation_scan_elapsed
        period = 4.0 * limit
        phase = travel % period
        if phase <= limit:
            return phase
        if phase <= 3.0 * limit:
            return 2.0 * limit - phase
        return phase - period

    def _publish_observation_scan(self, pos, now, dt, center_yaw):
        """保持观测点位置，按有界三角轨迹发布扫描偏航。"""
        if not self._observation_scan_active:
            self._observation_scan_active = True
            self._observation_scan_center_yaw = center_yaw
            self._observation_scan_elapsed = 0.0
        else:
            self._observation_scan_elapsed += max(0.0, dt)

        if self._hover_anchor is None:
            self._hover_anchor = pos
            self._hover_anchor_yaw = center_yaw
        self._hover_reason = "观测点航向扫描"
        yaw = _normalize_angle(
            self._observation_scan_center_yaw
            + self._observation_scan_offset())
        self._publish(self._hover_anchor, (0.0, 0.0, 0.0), yaw, now)
        return yaw

    def _stop_observation_scan(self):
        self._observation_scan_active = False
        self._observation_scan_center_yaw = None
        self._observation_scan_elapsed = 0.0

    def _publish_hover(self, pos, now, reason, yaw_override=None):
        """安全保持：锚定进入时刻保持的位置/航向，速度=0，不做高度夹取。

        #13 修复：不再逐拍追随当前位姿（那会让 setpoint 跟着漂移、无拉回力）。
        进入保持时冻结锚点，之后逐拍发同一 setpoint，位置闭环把漂移拉回锚点。
        """
        self._stop_observation_scan()
        self._ctrl.reset()
        entering = self._hover_reason is None
        if reason != self._hover_reason:
            rospy.loginfo("进入安全悬停：%s", reason)
            self._hover_reason = reason
        if entering or self._hover_anchor is None:
            if (self._mission_state == "SAFE_HOLD"
                    and self._hold_predict_time > 0.0):
                latch_near = (
                    self._hold_latch_anchor is not None
                    and self._goal is not None
                    and math.hypot(self._goal[0] - self._hold_latch_anchor[0],
                                   self._goal[1] - self._hold_latch_anchor[1])
                    <= self._hold_latch_radius
                    and math.hypot(pos[0] - self._hold_latch_anchor[0],
                                   pos[1] - self._hold_latch_anchor[1])
                    <= self._hold_latch_radius)
                if latch_near:
                    # 锚点闩锁（#108）：同 goal 重入恢复首个锚点，止住累积走锚。
                    self._hover_anchor = self._hold_latch_anchor
                    self._hover_anchor_yaw = self._hold_latch_yaw
                else:
                    # 预测锚定（#108）：锚点前移速度×刹车时间，抵消入场动量过冲。
                    off = [self._vel[i] * self._hold_predict_time
                           for i in range(3)]
                    mag = math.hypot(off[0], off[1])
                    if self._hold_predict_max > 0.0 and mag > self._hold_predict_max:
                        scale = self._hold_predict_max / mag
                        off = [off[0] * scale, off[1] * scale, off[2] * scale]
                    self._hover_anchor = tuple(pos[i] + off[i] for i in range(3))
                    self._hover_anchor_yaw = self._yaw
                    self._hold_latch_anchor = self._hover_anchor
                    self._hold_latch_yaw = self._hover_anchor_yaw
                    self._hold_latch_goal = self._goal
            else:
                self._hover_anchor = pos
                self._hover_anchor_yaw = self._yaw
        yaw = self._hover_anchor_yaw if yaw_override is None else yaw_override
        self._publish(self._hover_anchor, (0.0, 0.0, 0.0), yaw, now)

    def _publish(self, pos_sp, vel, yaw, now):
        sp = PositionTarget()
        sp.header.stamp = now
        sp.header.frame_id = "map"
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # 只用位置 + 速度 + yaw，其余位忽略；绝不发全忽略的 type_mask
        sp.type_mask = (PositionTarget.IGNORE_AFX
                        | PositionTarget.IGNORE_AFY
                        | PositionTarget.IGNORE_AFZ
                        | PositionTarget.IGNORE_YAW_RATE)

        # 统一 ENU 输出，ENU→NED 由 MAVROS 完成（见 __init__ 中说明）
        px, py, pz = pos_sp
        vx, vy, vz = vel
        sp.yaw = _normalize_angle(yaw)

        sp.position.x = px
        sp.position.y = py
        sp.position.z = pz
        sp.velocity.x = vx
        sp.velocity.y = vy
        sp.velocity.z = vz
        sp.yaw_rate = 0.0

        self._pub.publish(sp)
        if self._stream_since is None:
            self._stream_since = now
            rospy.loginfo("setpoint 流已开始（mission_control 确认 "
                          "/mavros/setpoint_raw/target_local 稳定后才会请求 OFFBOARD）")


def main():
    rospy.init_node("planning_avoidance")
    AvoidanceNode()
    rospy.spin()


if __name__ == "__main__":
    main()
