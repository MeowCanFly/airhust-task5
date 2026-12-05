#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""avoidance_node 契约行为单测（ROS 桩，不需要 roscore）。

覆盖 docs/interfaces.md v1 的关键条款：
  §2 唯一 setpoint 流、≥20 Hz      §3.1 valid 语义
  §4 状态名与保持行为              §5 超时阈值与锁存目标
  §6 墙体/边界由本包参数负责       §7 本包不得调用 mavros 服务
  §9 正常/空/无效/停止四类输入

运行：python3 tests/test_avoidance_node.py
"""

import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import ros_stubs  # noqa: E402

ros_stubs.install()
import avoidance_node as an  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from mavros_msgs.msg import PositionTarget, State  # noqa: E402
from mission_msgs.msg import Obstacle, ObstacleArray  # noqa: E402
from std_msgs.msg import String  # noqa: E402

SP_TOPIC = "/mavros/setpoint_raw/local"


def make_node(params=None):
    ros_stubs.reset(params)
    return an.AvoidanceNode()


def feed_pose(x=0.0, y=0.0, z=1.2, yaw=0.0):
    msg = PoseStamped()
    msg.header.stamp = _now()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    msg.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.orientation.w = math.cos(yaw / 2.0)
    ros_stubs.fire("/mavros/local_position/pose", msg)


def _now():
    import rospy
    return rospy.Time.now()


def feed_state(state="CROSS_OBSTACLES"):
    ros_stubs.fire("/mission/state", String(data=state))


def feed_goal(x=7.0, y=0.0, z=1.2):
    msg = PoseStamped()
    msg.header.stamp = _now()
    msg.header.frame_id = "map"
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    ros_stubs.fire("/mission/goal", msg)


def feed_obstacles(pillars=(), valid=True, stamp_sec=None):
    arr = ObstacleArray()
    arr.header.stamp = (_now() if stamp_sec is None
                        else ros_stubs._Time(stamp_sec))
    arr.header.frame_id = "map"
    arr.valid = valid
    for pillar in pillars:
        x, y = pillar[:2]
        radius = pillar[2] if len(pillar) > 2 else 0.1
        ob = Obstacle()
        ob.center.x = x
        ob.center.y = y
        ob.center.z = 0.0
        ob.radius = radius
        ob.height = 1.5
        arr.obstacles.append(ob)
    ros_stubs.fire("/pointcloud/obstacles", arr)


def feed_fcu(connected=True):
    msg = State()
    msg.connected = connected
    ros_stubs.fire("/mavros/state", msg)


def tick(dt=0.05):
    ros_stubs.advance(dt)
    ros_stubs.tick_timers()


def last_sp():
    msgs = ros_stubs.published(SP_TOPIC)
    return msgs[-1] if msgs else None


def prime(node, state="CROSS_OBSTACLES", pillars=(), valid=True):
    """标准可用输入：位姿 + 状态 + 目标 + 障碍。"""
    feed_pose()
    feed_state(state)
    feed_goal()
    feed_obstacles(pillars, valid)
    feed_fcu(True)


class TestStreamAndSafety(unittest.TestCase):

    def test_no_pose_no_output(self):
        make_node()
        tick()
        self.assertEqual(ros_stubs.published(SP_TOPIC), [])

    def test_hover_without_state_still_streams(self):
        # INIT 前状态机还没发消息：setpoint 流必须先建立（供 OFFBOARD 预检）
        make_node()
        feed_pose()
        tick()
        sp = last_sp()
        self.assertIsNotNone(sp)
        self.assertEqual((sp.velocity.x, sp.velocity.y, sp.velocity.z),
                         (0.0, 0.0, 0.0))

    def test_hover_without_goal(self):
        make_node()
        feed_pose()
        feed_state()
        feed_obstacles()
        tick()
        sp = last_sp()
        self.assertEqual(sp.velocity.x, 0.0)

    def test_state_timeout_holds(self):
        node = make_node()
        prime(node)
        tick()
        ros_stubs.advance(2.5)     # 状态超时 2.0 s
        feed_pose()                # 位姿保持新鲜
        tick()
        sp = last_sp()
        self.assertEqual((sp.velocity.x, sp.velocity.y), (0.0, 0.0))

    def test_unknown_state_holds(self):
        node = make_node()
        prime(node, state="FLY_SIDEWAYS")
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_hold_states(self):
        for state in ("SAFE_HOLD", "ABORT", "DONE", "LAND"):
            node = make_node()
            prime(node, state=state)
            tick()
            sp = last_sp()
            self.assertEqual((sp.velocity.x, sp.velocity.y), (0.0, 0.0),
                             "%s 应保持位置" % state)

    def test_pose_timeout_holds_last_position(self):
        node = make_node()
        prime(node)
        tick()
        ros_stubs.advance(0.8)     # 位姿超时 0.5 s
        tick()
        sp = last_sp()
        self.assertIsNotNone(sp)   # 流不断
        self.assertEqual((sp.velocity.x, sp.velocity.y), (0.0, 0.0))
        self.assertAlmostEqual(sp.position.x, 0.0, places=6)

    def test_fcu_disconnect_holds(self):
        node = make_node()
        prime(node)
        feed_fcu(False)
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_no_services_ever(self):
        # 契约 §7：set_mode / arming / land 归 mission_control
        node = make_node()
        prime(node)
        for _ in range(5):
            tick()
        self.assertEqual(ros_stubs.SERVICES, [])

    def test_rate_floor_20hz(self):
        node = make_node({"~setpoint_rate": 5.0})
        self.assertEqual(node._rate, 20.0)
        period, _cb = ros_stubs.TIMERS[0]
        self.assertAlmostEqual(period, 0.05, places=6)


class TestObstacleSemantics(unittest.TestCase):

    def test_cross_requires_obstacle_data(self):
        node = make_node()
        feed_pose()
        feed_state("CROSS_OBSTACLES")
        feed_goal()
        tick()                      # 从未收到障碍数据
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_cross_stale_obstacles_hover(self):
        node = make_node()
        prime(node)
        tick()
        ros_stubs.advance(0.8)      # 障碍超时 0.5 s
        feed_pose()
        feed_state()
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_cross_invalid_immediate_hover(self):
        node = make_node()
        prime(node, pillars=[(2.0, 0.0)], valid=False)
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_valid_empty_flies(self):
        node = make_node()
        prime(node, pillars=(), valid=True)
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)

    def test_invalid_content_ignored_other_states(self):
        # GATE_ALIGN 不强制障碍数据；valid=false 的内容必须被忽略
        node = make_node()
        prime(node, state="GATE_ALIGN", pillars=[(2.0, 0.0)], valid=False)
        tick()
        blocked = last_sp().velocity.x
        node2 = make_node()
        prime(node2, state="GATE_ALIGN", pillars=(), valid=True)
        tick()
        free = last_sp().velocity.x
        self.assertAlmostEqual(blocked, free, places=9)

    def test_stale_obstacles_ignored_other_states(self):
        node = make_node()
        prime(node, state="GATE_ALIGN")
        tick()
        ros_stubs.advance(0.8)
        feed_pose()
        feed_state("GATE_ALIGN")
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)

    def test_pillar_ahead_slows_or_deflects(self):
        node = make_node()
        prime(node, pillars=[(0.6, 0.0)])
        tick()
        sp = last_sp()
        free_node = make_node()
        prime(free_node)
        tick()
        free = last_sp()
        self.assertLess(math.hypot(sp.velocity.x, sp.velocity.y),
                        math.hypot(free.velocity.x, free.velocity.y) + 1e-9)


class TestGoalSemantics(unittest.TestCase):

    def test_latched_goal_never_expires(self):
        node = make_node()
        prime(node)                  # t=0 收到目标
        for _ in range(60):          # 30 s，状态按契约 1 Hz 重复
            ros_stubs.advance(0.5)
            feed_pose()
            feed_state()
            feed_obstacles()
            tick()
        self.assertGreater(last_sp().velocity.x, 0.0)

    def test_new_goal_replaces(self):
        node = make_node()
        prime(node)
        tick()
        feed_goal(-5.0, 0.0, 1.2)    # 反方向新目标（场地内 x>=-0.5 夹取另测）
        tick()
        self.assertLess(last_sp().velocity.x, 0.0)

    def test_reached_hovers(self):
        node = make_node()
        feed_pose(6.9, 0.0, 1.2)
        feed_state()
        feed_goal(7.0, 0.0, 1.2)
        feed_obstacles()
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)


class TestSpeedAndLimits(unittest.TestCase):

    def test_low_speed_states(self):
        node = make_node()
        prime(node, state="GATE_CROSS")
        tick()
        sp = last_sp()
        self.assertLessEqual(math.hypot(sp.velocity.x, sp.velocity.y),
                             0.3 + 1e-9)

    def test_normal_speed_cap(self):
        node = make_node()
        prime(node)
        tick()
        sp = last_sp()
        self.assertLessEqual(math.hypot(sp.velocity.x, sp.velocity.y),
                             0.8 + 1e-9)

    def test_navigation_z_clamped(self):
        node = make_node()
        prime(node)
        feed_pose(0.0, 0.0, 1.75)   # 已接近 max_z
        feed_goal(7.0, 0.0, 5.0)
        for _ in range(10):
            tick()
        self.assertLessEqual(last_sp().position.z, 1.8 + 1e-9)

    def test_hover_does_not_force_takeoff(self):
        node = make_node()
        feed_pose(0.0, 0.0, 0.0)    # 贴地
        feed_state("INIT")
        tick()                       # 无目标 → 悬停
        self.assertAlmostEqual(last_sp().position.z, 0.0, places=6)

    def test_bounds_hard_clamp(self):
        node = make_node()
        prime(node)
        feed_pose(16.4, 0.0, 1.2)   # 已贴近右边界
        feed_goal(30.0, 0.0, 1.2)   # 场地外目标
        for _ in range(20):
            tick()
        self.assertLessEqual(last_sp().position.x, 16.5 - 0.05 + 1e-9)

    def test_wall_repulsion_active(self):
        # 默认墙体：跳关通道隔墙 y[-2.2,-2.0]（上游 SDF 墙中心 world y=-6.1），
        # 从上方朝墙飞应被顶住
        node = make_node()
        feed_pose(3.0, -1.5, 1.2)
        feed_state("RETURN_CORRIDOR")
        feed_goal(3.0, -3.5, 1.2)
        feed_obstacles()
        tick()
        self.assertGreater(last_sp().velocity.y, 0.0)


class TestOutputFormat(unittest.TestCase):

    def test_type_mask_and_frame(self):
        node = make_node()
        prime(node)
        tick()
        sp = last_sp()
        self.assertEqual(sp.coordinate_frame, PositionTarget.FRAME_LOCAL_NED)
        self.assertEqual(sp.type_mask,
                         PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY
                         | PositionTarget.IGNORE_AFZ
                         | PositionTarget.IGNORE_YAW_RATE)
        self.assertNotEqual(sp.type_mask, 4095)  # 绝不发全忽略

    def test_enu_passthrough(self):
        node = make_node()
        prime(node)
        tick()
        sp = last_sp()
        self.assertGreater(sp.velocity.x, 0.0)   # 目标在 +x
        self.assertAlmostEqual(sp.position.y, 0.0, places=6)
        self.assertGreater(sp.position.z, 0.0)

    def test_enu_y_axis_flight(self):
        # 朝 +y(ENU) 飞：输出仍按 ENU 直发（ENU→NED 由 MAVROS 完成，
        # PR #36 评审：节点不得预转换，否则 local_cb 双重转换）
        node = make_node()
        feed_pose(1.0, 2.0, 1.2)
        feed_state()
        feed_goal(1.0, 6.0, 1.2)
        feed_obstacles()
        tick()
        sp = last_sp()
        self.assertGreater(sp.velocity.y, 0.0)   # ENU +y 速度原样发出
        self.assertAlmostEqual(sp.velocity.x, 0.0, places=6)
        self.assertGreater(sp.position.z, 0.0)   # 高度不做取反
        self.assertAlmostEqual(sp.position.y, 2.0 + sp.velocity.y * 0.35,
                               places=6)


class TestWallAndBoundsParams(unittest.TestCase):

    def test_default_walls_parsed(self):
        node = make_node()
        self.assertEqual(len(node._walls), 3)
        self.assertAlmostEqual(node._walls[0].xmin, 0.5)
        # 底部两段隔墙 y 范围按上游 SDF 墙中心换算（PR #36 评审）
        self.assertAlmostEqual(node._walls[0].ymin, -2.2)
        self.assertAlmostEqual(node._walls[0].ymax, -2.0)
        self.assertAlmostEqual(node._walls[1].ymin, -2.2)
        self.assertAlmostEqual(node._walls[1].ymax, -2.0)
        self.assertAlmostEqual(node._walls[2].ymin, 0.9)

    def test_custom_walls(self):
        node = make_node({"~walls": "1,2,3,4;5,6,7,8,0,3"})
        self.assertEqual(len(node._walls), 2)
        self.assertAlmostEqual(node._walls[1].zmax, 3.0)

    def test_bad_wall_entries_skipped(self):
        node = make_node({"~walls": "2,1,0,1;garbage;1,2,3,4"})
        # "2,1,..." xmin>=xmax 非法；"garbage" 无法解析 → 只剩 1 段
        self.assertEqual(len(node._walls), 1)

    def test_bounds_disabled(self):
        node = make_node({"~bounds": "0,0,0,0"})
        self.assertIsNone(node._bounds)

    def test_near_params_loaded_and_memory_capped_to_timeout(self):
        node = make_node({
            "~body_half_width": 0.2,
            "~near_stop_surface": 0.12,
            "~near_slow_surface": 0.7,
            "~near_stop_speed": 0.2,
            "~near_obstacle_memory": 2.0,
        })
        self.assertAlmostEqual(node._params.body_half_width, 0.2)
        self.assertAlmostEqual(node._params.near_stop_surface, 0.12)
        self.assertAlmostEqual(node._params.near_slow_surface, 0.7)
        self.assertAlmostEqual(node._params.near_stop_speed, 0.2)
        self.assertAlmostEqual(node._near_obstacle_memory,
                               node._obstacle_timeout)


class TestIssue13YawAndHoverAnchor(unittest.TestCase):
    """#13：精确穿越阶段偏航冻结 + 悬停位置锚定。"""

    def test_precise_state_yaw_frozen_not_bearing(self):
        # GATE_CROSS：目标在 +y（方位角 +90°），但偏航应冻结为进入时航向 0
        node = make_node()
        feed_pose(0.0, 0.0, 1.2, yaw=0.0)
        feed_state("GATE_CROSS")
        feed_goal(0.0, 7.0, 1.2)
        feed_obstacles()
        tick()
        sp = last_sp()
        self.assertAlmostEqual(sp.yaw, 0.0, places=6)   # 不追 +90° 方位角
        self.assertGreater(sp.velocity.y, 0.0)          # 仍朝目标平移

    def test_precise_yaw_captures_entry_heading(self):
        node = make_node()
        feed_pose(0.0, 0.0, 1.2, yaw=0.5)
        feed_state("GATE_ALIGN")
        feed_goal(0.0, 7.0, 1.2)
        feed_obstacles()
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.5, places=6)

    def test_precise_yaw_stays_frozen_as_bearing_changes(self):
        node = make_node()
        feed_pose(0.0, 0.0, 1.2, yaw=0.0)
        feed_state("GATE_CROSS")
        feed_goal(0.0, 7.0, 1.2)
        feed_obstacles()
        tick()
        # 位置移动使方位角变化，偏航仍冻结
        feed_pose(0.5, 1.0, 1.2, yaw=0.0)
        feed_obstacles()
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.0, places=6)

    def test_precise_yaw_survives_goal_updates_until_state_changes(self):
        make_node()
        feed_state("GATE_ALIGN")
        feed_pose(7.0, 2.0, 1.2, yaw=0.2)
        feed_goal(10.0, 2.0, 1.2)
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.2, places=6)

        # New vision estimates adjust position while still aligning to this gate.
        for target_y, measured_yaw in ((2.1, 0.5), (2.2, 0.8)):
            with self.subTest(target_y=target_y):
                feed_pose(7.0, 2.0, 1.2, yaw=measured_yaw)
                feed_goal(10.0, target_y, 1.2)
                tick()
                self.assertAlmostEqual(last_sp().yaw, 0.2, places=6)
                self.assertGreater(last_sp().velocity.y, 0.0)

        feed_state("GATE_CROSS")
        feed_goal(11.0, 2.2, 1.2)
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.0, places=6)

    def test_precise_yaw_survives_arrival_hold(self):
        make_node()
        feed_state("GATE_ALIGN")
        feed_pose(7.0, 2.0, 1.2, yaw=0.2)
        feed_goal(9.0, 2.0, 1.2)
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.2, places=6)

        feed_pose(9.0, 2.0, 1.2, yaw=0.8)
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.2, places=6)
        self.assertEqual(last_sp().velocity.x, 0.0)

        feed_state("SAFE_HOLD")
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.8, places=6)

    def test_nav_far_goal_uses_bearing(self):
        node = make_node()
        feed_pose(0.0, 0.0, 1.2, yaw=0.0)
        feed_state("CROSS_OBSTACLES")
        feed_goal(0.0, 7.0, 1.2)     # 远目标，方位角 +90°
        feed_obstacles()
        tick()
        self.assertAlmostEqual(last_sp().yaw, math.pi / 2.0, places=6)

    def test_nav_near_goal_yaw_frozen(self):
        # 距目标 0.5 m（reach_tol 0.25 < 0.5 < yaw_freeze_dist 0.6）：
        # 仍导航但偏航冻结为当前航向，不追方位角
        node = make_node()
        feed_pose(6.6, 0.3, 1.2, yaw=0.0)
        feed_state("CROSS_OBSTACLES")
        feed_goal(7.0, 0.0, 1.2)     # 方位角 atan2(-0.3, 0.4) ≈ -37°
        feed_obstacles()
        tick()
        sp = last_sp()
        self.assertGreater(math.hypot(sp.velocity.x, sp.velocity.y), 0.0)
        self.assertAlmostEqual(sp.yaw, 0.0, places=6)

    def test_hover_anchor_resists_drift(self):
        node = make_node()
        feed_pose(5.0, 2.0, 1.2)
        feed_state("SAFE_HOLD")
        feed_goal(7.0, 0.0, 1.2)
        feed_obstacles()
        tick()
        self.assertAlmostEqual(last_sp().position.x, 5.0, places=6)
        # 位姿漂移后，setpoint 仍锚定进入时刻位置（不追随）
        feed_pose(5.4, 2.5, 1.2)
        tick()
        sp = last_sp()
        self.assertAlmostEqual(sp.position.x, 5.0, places=6)
        self.assertAlmostEqual(sp.position.y, 2.0, places=6)
        self.assertEqual((sp.velocity.x, sp.velocity.y), (0.0, 0.0))

    def test_hover_anchor_yaw_frozen(self):
        node = make_node()
        feed_pose(5.0, 2.0, 1.2, yaw=0.3)
        feed_state("SAFE_HOLD")
        feed_obstacles()
        tick()
        feed_pose(5.0, 2.0, 1.2, yaw=0.9)   # 航向漂移
        tick()
        self.assertAlmostEqual(last_sp().yaw, 0.3, places=6)

    def test_anchor_cleared_on_new_goal(self):
        node = make_node()
        feed_pose(5.0, 2.0, 1.2)
        feed_state("SAFE_HOLD")
        feed_obstacles()
        tick()
        # 新目标 + 恢复导航 → 清除锚点并重新飞
        feed_state("CROSS_OBSTACLES")
        feed_goal(8.0, 2.0, 1.2)
        feed_pose(5.0, 2.0, 1.2)
        feed_obstacles()
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)
        self.assertIsNone(node._hover_anchor)


class TestPredictiveHoldAnchor(unittest.TestCase):
    """#108：SAFE_HOLD 预测锚定（抵消入场动量过冲）+ 锚点闩锁（止累积走锚）。"""

    def _moving_pose(self, x=5.0, y0=2.0, vy=1.0, steps=6):
        # 以 vy 匀速 +y 喂位姿（每拍 0.05 s），建立速度估计；返回末帧 y。
        feed_pose(x, y0, 1.2)
        tick()
        for i in range(1, steps):
            feed_pose(x, y0 + vy * 0.05 * i, 1.2)
            tick()
        return y0 + vy * 0.05 * (steps - 1)

    def test_predictive_anchor_shifts_with_velocity(self):
        make_node({"~hold_predict_time": 0.3, "~hold_predict_max": 0.4})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=1.0)
        feed_state("SAFE_HOLD")
        tick()
        sp = last_sp()
        # 锚点沿速度方向（+y）前移，抵消入场动量过冲。
        self.assertGreater(sp.position.y, ylast + 0.05)
        self.assertAlmostEqual(sp.position.x, 5.0, places=6)
        self.assertEqual((sp.velocity.x, sp.velocity.y), (0.0, 0.0))

    def test_predictive_offset_clamped(self):
        make_node({"~hold_predict_time": 0.3, "~hold_predict_max": 0.2})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=3.0)   # 高速 → 水平偏移钳到 0.2 m
        feed_state("SAFE_HOLD")
        tick()
        self.assertLessEqual(last_sp().position.y - ylast, 0.2 + 1e-6)

    def test_fixed_height_no_z_prediction(self):
        # #47 准则1-A 定高隔离：z 恒定（vz=0）→ 预测锚点 z 不前移，
        # 水平前移与高度解耦，证明漂移抑制不依赖高度耦合。
        make_node({"~hold_predict_time": 0.3, "~hold_predict_max": 0.4})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=1.0)   # z 恒 1.2
        feed_state("SAFE_HOLD")
        tick()
        sp = last_sp()
        self.assertAlmostEqual(sp.position.z, 1.2, places=6)
        self.assertGreater(sp.position.y, ylast + 0.05)

    def test_vertical_velocity_predicts_z(self):
        # #47 准则1-A 对照：垂直速度（vz>0）→ z 锚点按 vz×hold_predict_time
        # 前移，水平静止不前移；预测由速度驱动而非高度本身。
        make_node({"~hold_predict_time": 0.3, "~hold_predict_max": 0.4})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        feed_pose(5.0, 2.0, 1.0)
        tick()
        for i in range(1, 6):
            feed_pose(5.0, 2.0, 1.0 + 1.0 * 0.05 * i)
            tick()
        zlast = 1.0 + 1.0 * 0.05 * 5
        feed_state("SAFE_HOLD")
        tick()
        sp = last_sp()
        self.assertGreater(sp.position.z, zlast + 0.02)
        self.assertAlmostEqual(sp.position.x, 5.0, places=6)
        self.assertAlmostEqual(sp.position.y, 2.0, places=6)

    def test_anchor_latch_reuses_first_on_reentry(self):
        # 集成时序（#108 修复）：mission_control 每次 SAFE_HOLD/恢复重发
        # goal=当前位姿（force bump goal_version），闩锁须按距首锚点匹配存活。
        make_node({"~hold_predict_time": 0.3, "~hold_predict_max": 0.4,
                   "~hold_latch_radius": 1.0})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=1.0)
        feed_state("SAFE_HOLD")
        feed_goal(5.0, ylast, 1.2)   # 重发 goal=当前位姿
        tick()
        first = (last_sp().position.x, last_sp().position.y)
        # 离开保持→重入，重发 goal=当前已漂位姿（仍近首锚）；闩锁恢复首锚点。
        feed_state("GATE_CROSS")
        feed_pose(5.0, 2.4, 1.2)
        feed_goal(5.0, 2.4, 1.2)
        tick()
        feed_state("SAFE_HOLD")
        feed_pose(5.0, 2.5, 1.2)
        feed_goal(5.0, 2.5, 1.2)
        tick()
        sp = last_sp()
        self.assertAlmostEqual(sp.position.x, first[0], places=6)
        self.assertAlmostEqual(sp.position.y, first[1], places=6)

    def test_latch_cleared_when_goal_far_from_anchor(self):
        # 换 passage：重发 goal 远离首锚点 → 清除闩锁。
        node = make_node({"~hold_predict_time": 0.3, "~hold_latch_radius": 1.0})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=1.0)
        feed_state("SAFE_HOLD")
        feed_goal(5.0, ylast, 1.2)
        tick()
        self.assertIsNotNone(node._hold_latch_anchor)
        feed_goal(12.0, 2.0, 1.2)   # 远新目标（距首锚 >1 m）
        self.assertIsNone(node._hold_latch_anchor)

    def test_latch_cleared_on_new_goal(self):
        node = make_node({"~hold_predict_time": 0.3})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        self._moving_pose(vy=1.0)
        feed_state("SAFE_HOLD")
        tick()
        self.assertIsNotNone(node._hold_latch_anchor)
        feed_goal(9.0, 2.0, 1.2)   # 新目标清除闩锁
        self.assertIsNone(node._hold_latch_anchor)
        self.assertIsNone(node._hold_latch_goal)

    def test_non_safe_hold_uses_current_pose(self):
        make_node({"~hold_predict_time": 0.3})
        feed_goal(7.0, 2.0, 1.2)
        feed_obstacles()
        ylast = self._moving_pose(vy=1.0)
        feed_state("ABORT")   # 非 SAFE_HOLD 仍锚当前位姿，不前移
        tick()
        self.assertAlmostEqual(last_sp().position.y, ylast, places=6)


class TestObservationYawScan(unittest.TestCase):
    """#13/#47：只在门/环观测点悬停时做有界偏航搜索。"""

    def _start_scan(self, state="GATE_ALIGN"):
        node = make_node({
            "~align_yaw_scan_limit_deg": 5.0,
            "~align_yaw_scan_rate_deg": 20.0,
        })
        feed_pose(7.0, 0.0, 1.2, yaw=0.0)
        feed_state(state)
        feed_goal(7.0, 0.0, 1.2)
        feed_obstacles()
        tick()
        return node

    def _advance_scan(self, steps):
        angles = []
        for _ in range(steps):
            feed_pose(7.0, 0.0, 1.2, yaw=0.0)
            tick()
            angles.append(math.degrees(last_sp().yaw))
        return angles

    def test_positive_scan_sequence_holds_position(self):
        node = self._start_scan()
        self.assertTrue(node._observation_scan_active)
        self.assertAlmostEqual(math.degrees(last_sp().yaw), 0.0, places=6)

        angles = self._advance_scan(5)
        for actual, expected in zip(angles, (1.0, 2.0, 3.0, 4.0, 5.0)):
            self.assertAlmostEqual(actual, expected, places=6)

        sp = last_sp()
        self.assertAlmostEqual(sp.position.x, 7.0, places=6)
        self.assertAlmostEqual(sp.position.y, 0.0, places=6)
        self.assertAlmostEqual(sp.position.z, 1.2, places=6)
        self.assertEqual((sp.velocity.x, sp.velocity.y, sp.velocity.z),
                         (0.0, 0.0, 0.0))

    def test_default_angle_sequence_is_60deg_at_20deg_per_second(self):
        node = make_node()
        feed_pose(7.0, 0.0, 1.2, yaw=0.0)
        feed_state("GATE_ALIGN")
        feed_goal(7.0, 0.0, 1.2)
        feed_obstacles()
        tick()
        self.assertAlmostEqual(math.degrees(last_sp().yaw), 0.0, places=6)

        angles = []
        for _ in range(8):
            feed_pose(7.0, 0.0, 1.2, yaw=0.0)
            feed_state("GATE_ALIGN")
            tick(dt=0.5)
            angles.append(math.degrees(last_sp().yaw))
        expected = (10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 50.0, 40.0)
        for actual, target in zip(angles, expected):
            self.assertAlmostEqual(actual, target, places=6)
        self.assertTrue(node._observation_scan_active)

    def test_scan_reverses_at_both_bounds(self):
        node = self._start_scan()
        angles = self._advance_scan(16)
        self.assertAlmostEqual(max(angles), 5.0, places=6)
        self.assertAlmostEqual(min(angles), -5.0, places=6)
        self.assertAlmostEqual(angles[4], 5.0, places=6)   # 第 5 步到正边界
        self.assertAlmostEqual(angles[8], 1.0, places=6)   # 已反向
        self.assertAlmostEqual(angles[14], -5.0, places=6)  # 负边界
        self.assertAlmostEqual(angles[15], -4.0, places=6)  # 负边界后反向
        self.assertTrue(node._observation_scan_active)

    def test_ring_align_scans(self):
        node = self._start_scan("RING_ALIGN")
        self.assertTrue(node._observation_scan_active)
        self.assertAlmostEqual(math.degrees(last_sp().yaw), 0.0, places=6)

    def test_no_scan_before_reached_or_in_cross_state(self):
        node = make_node({
            "~align_yaw_scan_limit_deg": 5.0,
            "~align_yaw_scan_rate_deg": 20.0,
        })
        feed_pose(0.0, 0.0, 1.2)
        feed_state("GATE_ALIGN")
        feed_goal(7.0, 0.0, 1.2)
        feed_obstacles()
        tick()
        self.assertFalse(node._observation_scan_active)

        node = self._start_scan("GATE_CROSS")
        self.assertFalse(node._observation_scan_active)

    def test_state_change_stops_scan_immediately(self):
        node = self._start_scan()
        self._advance_scan(2)
        self.assertTrue(node._observation_scan_active)

        feed_state("GATE_CROSS")
        tick()
        self.assertFalse(node._observation_scan_active)
        self.assertAlmostEqual(last_sp().yaw, 0.0, places=6)

    def test_goal_update_stops_scan_until_leaving_reached(self):
        node = self._start_scan()
        self._advance_scan(2)

        feed_goal(7.1, 0.0, 1.2)
        self.assertFalse(node._observation_scan_active)
        feed_pose(7.0, 0.0, 1.2, yaw=0.0)
        tick()
        self.assertFalse(node._observation_scan_active)
        self.assertAlmostEqual(last_sp().yaw, 0.0, places=6)

        # New goal 仍在到点容差内，也不能立即重启旧扫描。
        feed_pose(7.2, 0.0, 1.2, yaw=0.0)
        tick()
        self.assertFalse(node._observation_scan_active)

        # 真正离开 reached 后，下一次到达才允许新的扫描。
        feed_pose(7.5, 0.0, 1.2, yaw=0.0)
        tick()
        self.assertFalse(node._observation_scan_active)
        feed_pose(7.1, 0.0, 1.2, yaw=0.0)
        tick()
        self.assertTrue(node._observation_scan_active)

    def test_safe_hold_stops_scan(self):
        node = self._start_scan()
        self._advance_scan(2)
        feed_state("SAFE_HOLD")
        tick()
        self.assertFalse(node._observation_scan_active)
        self.assertEqual((last_sp().velocity.x, last_sp().velocity.y),
                         (0.0, 0.0))

    def test_no_goal_never_scans(self):
        node = make_node({
            "~align_yaw_scan_limit_deg": 5.0,
            "~align_yaw_scan_rate_deg": 20.0,
        })
        feed_pose(7.0, 0.0, 1.2)
        feed_state("GATE_ALIGN")
        tick()
        self.assertFalse(node._observation_scan_active)
        self.assertEqual((last_sp().velocity.x, last_sp().velocity.y),
                         (0.0, 0.0))


class TestIssue80NearRangeSafety(unittest.TestCase):
    """#80：近距制动与单帧有效空列表短时记忆。"""

    def test_pillar_at_03m_center_distance_brakes(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        sp = last_sp()
        self.assertLessEqual(
            math.hypot(sp.velocity.x, sp.velocity.y), 0.15 + 1e-9)
        self.assertLessEqual(sp.velocity.x, 0.0)

    def test_valid_empty_does_not_clear_recent_near_obstacle(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        feed_pose()
        feed_obstacles([])
        tick()
        sp = last_sp()
        self.assertLessEqual(
            math.hypot(sp.velocity.x, sp.velocity.y), 0.15 + 1e-9)
        self.assertLessEqual(sp.velocity.x, 0.0)

    def test_delayed_valid_empty_stays_braked_at_02s(self):
        node = make_node()
        ros_stubs.advance(1.0)  # header.stamp=0 被视为缺省时刻，用非零基线测真实滞后
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        ros_stubs.advance(0.2)
        feed_pose()
        feed_obstacles([], stamp_sec=1.0)  # 等效 0.2 s 障碍输出延迟
        tick()
        sp = last_sp()
        self.assertLessEqual(
            math.hypot(sp.velocity.x, sp.velocity.y), 0.15 + 1e-9)
        self.assertLessEqual(sp.velocity.x, 0.0)

    def test_memory_expires_and_navigation_recovers(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        feed_pose()
        feed_obstacles([])
        tick()
        ros_stubs.advance(0.4)
        feed_pose()
        feed_state()
        feed_obstacles([])
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)
        self.assertIsNone(node._hover_anchor)

    def test_delayed_beyond_memory_uses_normal_empty_semantics(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        ros_stubs.advance(0.5)
        feed_pose()
        feed_state()
        feed_obstacles([])
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)

    def test_delayed_empty_beyond_input_timeout_hovers(self):
        node = make_node()
        ros_stubs.advance(1.0)
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        ros_stubs.advance(0.6)
        feed_pose()
        feed_state()
        feed_obstacles([], stamp_sec=1.0)
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)

    def test_reappeared_obstacle_brakes_again_without_lock(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        feed_pose()
        feed_obstacles([(2.0, 0.0)])
        tick()
        redirected = last_sp()
        self.assertGreater(
            math.hypot(redirected.velocity.x, redirected.velocity.y), 0.0)
        feed_pose()
        feed_obstacles([(0.3, 0.0)])
        tick()
        self.assertLessEqual(
            math.hypot(last_sp().velocity.x, last_sp().velocity.y),
            0.15 + 1e-9)
        self.assertLessEqual(last_sp().velocity.x, 0.0)

    def test_reappeared_outside_stop_zone_resumes_slow_detour(self):
        node = make_node()
        prime(node, pillars=[(0.3, 0.0)])
        tick()
        feed_pose()
        feed_obstacles([(0.6, 0.0)])
        tick()
        sp = last_sp()
        self.assertGreater(math.hypot(sp.velocity.x, sp.velocity.y), 0.0)
        self.assertLessEqual(
            math.hypot(sp.velocity.x, sp.velocity.y), 0.35 + 1e-9)
        self.assertGreater(abs(sp.velocity.y), 0.1)

    def test_memory_scope_is_cross_obstacles_only(self):
        node = make_node()
        prime(node, state="GATE_CROSS", pillars=[(0.3, 0.0)])
        tick()
        self.assertLessEqual(
            math.hypot(last_sp().velocity.x, last_sp().velocity.y),
            0.15 + 1e-9)
        self.assertLessEqual(last_sp().velocity.x, 0.0)
        feed_pose()
        feed_obstacles([])
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)


class TestIssue46InputRecovery(unittest.TestCase):
    """#46：障碍输入中断后恢复有效，导航必须自动续航（不只是中断→悬停）。"""

    def test_invalid_then_valid_recovers_navigation(self):
        node = make_node()
        prime(node, pillars=[(2.0, 0.0)], valid=False)
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)      # 中断→悬停
        self.assertIsNotNone(node._hover_anchor)
        # 障碍输入恢复有效（位姿保持新鲜）
        feed_pose()
        feed_obstacles([(2.0, 0.0)], valid=True)
        tick()
        sp = last_sp()
        self.assertGreater(math.hypot(sp.velocity.x, sp.velocity.y), 0.0)  # 续航
        self.assertIsNone(node._hover_anchor)            # 恢复导航清除锚点

    def test_stale_then_fresh_recovers_navigation(self):
        node = make_node()
        prime(node, pillars=[(2.0, 0.0)])
        tick()
        self.assertGreater(last_sp().velocity.x, 0.0)    # 正常导航
        ros_stubs.advance(0.8)                           # 障碍超时 >0.5 s
        feed_pose()
        feed_state()
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)      # 超时→悬停
        feed_pose()
        feed_state()
        feed_obstacles([(2.0, 0.0)], valid=True)         # 新鲜障碍恢复
        tick()
        self.assertGreater(math.hypot(last_sp().velocity.x,
                                      last_sp().velocity.y), 0.0)

    def test_recovery_restores_repulsion(self):
        # 恢复后斥力/绕行必须重新生效，而不是直直飞向柱子
        node = make_node()
        prime(node, pillars=[(0.6, 0.0)], valid=False)
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)
        feed_pose()
        feed_obstacles([(0.6, 0.0)], valid=True)
        tick()
        sp = last_sp()
        free = make_node()
        prime(free)
        tick()
        free_sp = last_sp()
        self.assertLess(math.hypot(sp.velocity.x, sp.velocity.y),
                        math.hypot(free_sp.velocity.x, free_sp.velocity.y) + 1e-9)

    def test_stop_then_resume_recovers(self):
        # 停发障碍（stop）→超时悬停；恢复发布有效障碍→续航
        node = make_node()
        prime(node, pillars=[(2.0, 0.0)])
        tick()
        ros_stubs.advance(0.8)                           # 期间无新障碍消息
        feed_pose()
        feed_state()
        tick()
        self.assertEqual(last_sp().velocity.x, 0.0)
        feed_pose()
        feed_obstacles([(2.0, 0.0)], valid=True)
        tick()
        self.assertGreater(math.hypot(last_sp().velocity.x,
                                      last_sp().velocity.y), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
