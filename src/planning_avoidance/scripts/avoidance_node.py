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
  - 场地边界与静态墙体由本包参数配置（契约 §6），默认值按
    docs/task-breakdown.md §3.1 的 map 区域推导，见 README。
  - 不修改感知目标、不决定任务阶段；阶段由 /mission/state 告知。

安全行为（契约 §5）：
  - 没有位姿不发指令；位姿超时 0.5 s → 保持最后位置。
  - 任务状态缺失/超时 2.0 s → 保持当前位置；未知状态名 → 保持。
  - SAFE_HOLD / ABORT / DONE / LAND → 原地保持。
  - CROSS_OBSTACLES 中障碍数据缺失、超时 0.5 s 或 valid=false → 立即安全悬停；
    valid=true 且空列表是正常结果（没有柱子），照常飞。
  - /mission/goal 锁存，不因发布时间旧而失效，只有新目标才替换。
  - GATE_CROSS / RING_CROSS 等精确通过状态降速（~low_speed_states）。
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

DEFAULT_OBSTACLES_TOPIC = "/pointcloud/obstacles"
DEFAULT_GOAL_TOPIC = "/mission/goal"
DEFAULT_STATE_TOPIC = "/mission/state"
DEFAULT_POSE_TOPIC = "/mavros/local_position/pose"
DEFAULT_MAVROS_STATE_TOPIC = "/mavros/state"
DEFAULT_SETPOINT_TOPIC = "/mavros/setpoint_raw/local"

# 静态墙体默认值（map 系），按 docs/task-breakdown.md §3.1 区域划分推导：
#   避障区(y>=-2)与跳关通道(y<=-2)隔墙，x 0.5~6.5，过渡区 x 6.5~7.5 留口
#   穿环区与跳关通道隔墙，x 7.5~11.5，过渡区 x 11.5~12.5 留口
#   穿门区(y>=1)与穿环区(y<=1)隔墙，x 7.5~11.5
# 格式 "xmin,xmax,ymin,ymax[,zmin,zmax]"，分号分隔；墙高默认 0~2 m。
DEFAULT_WALLS = ("0.5,6.5,-2.1,-1.9,0,2;"
                 "7.5,11.5,-2.1,-1.9,0,2;"
                 "7.5,11.5,0.9,1.1,0,2")
# 场地边界（map 系）：x -0.5~16.5，y -4~4（task-breakdown §3.1）
DEFAULT_BOUNDS = "-0.5,16.5,-4.0,4.0"


def _load_apf_params():
    """从 rospy 私参读势场参数，缺省值见 ApfParams。"""
    p = ApfParams()
    for name in ("k_att", "att_max", "v_max", "vz_max", "k_pz",
                 "rho0", "eta", "rep_max", "k_tan", "tan_band", "tan_align",
                 "z_margin", "reach_tol", "min_surface",
                 "stuck_time", "stuck_eps", "escape_time", "escape_gain",
                 "escape_rep_scale", "bounds_gain", "bounds_max",
                 "wall_slide_gain"):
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
        self._state_timeout = float(rospy.get_param("~state_timeout", 2.0))
        self._low_v_max = float(rospy.get_param("~low_v_max", 0.3))
        self._low_speed_states = frozenset(
            s.strip() for s in str(rospy.get_param(
                "~low_speed_states", "GATE_CROSS,RING_CROSS")).split(",")
            if s.strip())
        # enu: 直接发 map(ENU)，由 mavros 做 ENU→NED；ned: 本节点自己转
        self._output_frame = str(rospy.get_param("~output_frame", "enu")).lower()
        if self._output_frame not in ("enu", "ned"):
            rospy.logwarn("~output_frame=%s 无效，回退 enu", self._output_frame)
            self._output_frame = "enu"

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
        self._mission_state = None
        self._state_stamp = None
        self._fcu_connected = True   # 未收到 /mavros/state 前不阻塞
        self._last_tick = None
        self._stream_since = None
        self._hover_reason = None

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
                      "low_v_max=%.2f m/s, rho0=%.2f m, 墙体 %d 段",
                      self._rate, self._params.v_max, self._low_v_max,
                      self._params.rho0, len(self._walls))

    # ------------------------------------------------------------------ 回调

    def _on_pose(self, msg):
        pos = msg.pose.position
        self._pose = (pos.x, pos.y, pos.z)
        self._pose_stamp = _msg_stamp(msg)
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

    def _on_goal(self, msg):
        goal = msg.pose.position
        self._goal = (goal.x, goal.y, goal.z)
        self._ctrl.reset()
        self._hover_reason = None
        rospy.loginfo("收到新目标 (%.2f, %.2f, %.2f)", goal.x, goal.y, goal.z)

    def _on_state(self, msg):
        state = str(msg.data)
        if state != self._mission_state:
            rospy.loginfo("任务状态: %s -> %s", self._mission_state, state)
            self._ctrl.reset()
            self._hover_reason = None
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
        if cmd.reached:
            self._publish_hover(pos, now, "已到目标点")
            rospy.loginfo_throttle(2.0, "到达目标点 (%.2f, %.2f, %.2f)",
                                   self._goal[0], self._goal[1], self._goal[2])
            return

        self._hover_reason = None
        pos_sp = (pos[0] + cmd.vx * self._lead_time,
                  pos[1] + cmd.vy * self._lead_time,
                  pos[2] + cmd.vz * self._lead_time)
        pos_sp = self._clamp_setpoint(pos_sp)
        yaw = math.atan2(self._goal[1] - pos[1], self._goal[0] - pos[0])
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
          - valid=true 且空列表是正常结果，照常飞
        """
        fresh = (self._obstacles_stamp is not None
                 and (now - self._obstacles_stamp).to_sec() <= self._obstacle_timeout)
        usable = fresh and self._obstacles_valid
        if state in OBSTACLE_REQUIRED_STATES and not usable:
            return None
        return self._obstacles if usable else []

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

    def _publish_hover(self, pos, now, reason):
        """原地保持：位置=当前位姿、速度=0、yaw 保持，不做高度夹取。"""
        self._ctrl.reset()
        if reason != self._hover_reason:
            rospy.loginfo("进入安全悬停：%s", reason)
            self._hover_reason = reason
        self._publish(pos, (0.0, 0.0, 0.0), self._yaw, now)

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

        if self._output_frame == "ned":
            # (N, E, D) = (y, x, -z)，yaw_ned = pi/2 - yaw_enu
            px, py, pz = pos_sp[1], pos_sp[0], -pos_sp[2]
            vx, vy, vz = vel[1], vel[0], -vel[2]
            sp.yaw = _normalize_angle(math.pi / 2.0 - yaw)
        else:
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