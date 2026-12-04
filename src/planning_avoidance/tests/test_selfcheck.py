#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""selfcheck 自检工具单测（ROS 桩，不需要 roscore）。

两部分：
  1 判定函数（check_*）的纯逻辑：合成样本验证 PASS/FAIL 边界。
  2 mock 消息构造 + 真实投递 wiring：把桩 Publisher.publish 接到订阅回调，
    让 selfcheck 的 mock 输入真正驱动 avoidance_node，再回收 setpoint 判定，
    覆盖 #11 要求的三种输入（有效障碍 / 有效空列表 / valid=false）。

运行：python3 tests/test_selfcheck.py
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import ros_stubs  # noqa: E402

ros_stubs.install()
import avoidance_node as an  # noqa: E402
import selfcheck as sc  # noqa: E402
from mavros_msgs.msg import PositionTarget, State  # noqa: E402

OBS_TOPIC = "/pointcloud/obstacles"
POSE_TOPIC = "/mavros/local_position/pose"
SP_TOPIC = "/mavros/setpoint_raw/local"


def mk_sp(vx=0.0, vy=0.0, vz=0.0):
    sp = PositionTarget()
    sp.velocity.x, sp.velocity.y, sp.velocity.z = vx, vy, vz
    return sp


def samples(specs):
    """specs: [(t, vx, vy), ...] → [(t, PositionTarget), ...]"""
    return [(t, mk_sp(vx, vy)) for t, vx, vy in specs]


class TestCheckFunctions(unittest.TestCase):

    def test_stream_rate_pass(self):
        s = samples([(i / 30.0, 0.5, 0.0) for i in range(90)])  # 3 s @30 Hz
        ok, detail = sc.check_stream(s, 3.0)
        self.assertTrue(ok, detail)

    def test_stream_rate_fail_low(self):
        s = samples([(i / 10.0, 0.5, 0.0) for i in range(30)])  # 10 Hz
        ok, _ = sc.check_stream(s, 3.0)
        self.assertFalse(ok)

    def test_stream_empty_fail(self):
        ok, _ = sc.check_stream([], 3.0)
        self.assertFalse(ok)

    def test_detour_pass(self):
        s = samples([(i / 30.0, 0.4, 0.3) for i in range(90)])
        ok, detail = sc.check_detour(s)
        self.assertTrue(ok, detail)

    def test_detour_fail_straight(self):
        s = samples([(i / 30.0, 0.8, 0.0) for i in range(90)])  # 无侧向
        ok, _ = sc.check_detour(s)
        self.assertFalse(ok)

    def test_flies_pass(self):
        s = samples([(i / 30.0, 0.8, 0.0) for i in range(90)])
        ok, detail = sc.check_flies(s)
        self.assertTrue(ok, detail)

    def test_flies_fail_hover(self):
        s = samples([(i / 30.0, 0.0, 0.0) for i in range(90)])
        ok, _ = sc.check_flies(s)
        self.assertFalse(ok)

    def test_hover_pass(self):
        s = samples([(i / 30.0, 0.0, 0.0) for i in range(60)])
        ok, detail = sc.check_hover(s, warmup=0.3)
        self.assertTrue(ok, detail)

    def test_hover_fail_moving(self):
        s = samples([(i / 30.0, 0.5, 0.0) for i in range(60)])
        ok, _ = sc.check_hover(s, warmup=0.3)
        self.assertFalse(ok)

    def test_hover_warmup_ignored(self):
        # warmup 内还在动，之后停住 → 应判 PASS
        specs = [(i / 30.0, 0.5, 0.0) for i in range(6)]
        specs += [(0.3 + i / 30.0, 0.0, 0.0) for i in range(60)]
        ok, detail = sc.check_hover(samples(specs), warmup=0.3)
        self.assertTrue(ok, detail)

    def test_hover_empty_fail(self):
        ok, _ = sc.check_hover([], warmup=0.3)
        self.assertFalse(ok)

    def test_low_speed_pass(self):
        s = samples([(i / 30.0, 0.3, 0.0) for i in range(90)])
        ok, detail = sc.check_low_speed(s)
        self.assertTrue(ok, detail)

    def test_low_speed_fail(self):
        s = samples([(i / 30.0, 0.8, 0.0) for i in range(90)])
        ok, _ = sc.check_low_speed(s)
        self.assertFalse(ok)

    def test_near_brake_pass(self):
        s = samples([(i / 30.0, -0.1, 0.1) for i in range(60)])
        ok, detail = sc.check_near_brake(s)
        self.assertTrue(ok, detail)

    def test_near_brake_fail_forward(self):
        s = samples([(i / 30.0, 0.8, 0.0) for i in range(60)])
        ok, _ = sc.check_near_brake(s)
        self.assertFalse(ok)


class TestMockMessages(unittest.TestCase):

    def setUp(self):
        ros_stubs.reset()
        self.sc = sc.SelfCheck()

    def test_normal_obstacle_uses_center(self):
        self.sc.obs_mode = "normal"
        self.sc._tick_obs(None)
        arr = ros_stubs.published(OBS_TOPIC)[-1]
        self.assertTrue(arr.valid)
        self.assertEqual(len(arr.obstacles), 1)
        ob = arr.obstacles[0]
        # 真实 mission_msgs/Obstacle 用 center（Point），不是 x/y/z 字段
        self.assertAlmostEqual(ob.center.x, 3.0)
        self.assertAlmostEqual(ob.center.y, 0.0)
        self.assertAlmostEqual(ob.radius, 0.3)
        self.assertAlmostEqual(ob.height, 2.0)
        self.assertEqual(arr.header.frame_id, "map")

    def test_empty_valid_true(self):
        self.sc.obs_mode = "empty"
        self.sc._tick_obs(None)
        arr = ros_stubs.published(OBS_TOPIC)[-1]
        self.assertTrue(arr.valid)
        self.assertEqual(arr.obstacles, [])

    def test_near_uses_03m_center(self):
        self.sc.obs_mode = "near"
        self.sc._tick_obs(None)
        arr = ros_stubs.published(OBS_TOPIC)[-1]
        self.assertTrue(arr.valid)
        self.assertEqual(len(arr.obstacles), 1)
        self.assertAlmostEqual(arr.obstacles[0].center.x, 0.3)
        self.assertAlmostEqual(arr.obstacles[0].radius, 0.1)

    def test_invalid_has_decoy_content(self):
        self.sc.obs_mode = "invalid"
        self.sc._tick_obs(None)
        arr = ros_stubs.published(OBS_TOPIC)[-1]
        self.assertFalse(arr.valid)
        self.assertEqual(len(arr.obstacles), 1)  # 故意带内容验证下游忽略

    def test_stop_publishes_nothing(self):
        self.sc.obs_mode = "stop"
        self.sc._tick_obs(None)
        self.assertEqual(ros_stubs.published(OBS_TOPIC), [])

    def test_pose_frame_map(self):
        self.sc.pose_xyz = (2.0, 0.0, 1.2)
        self.sc._tick_pose(None)
        msg = ros_stubs.published(POSE_TOPIC)[-1]
        self.assertEqual(msg.header.frame_id, "map")
        self.assertAlmostEqual(msg.pose.position.x, 2.0)
        self.assertAlmostEqual(msg.pose.position.z, 1.2)


class TestWiredDelivery(unittest.TestCase):
    """把桩发布接到订阅回调，selfcheck mock 输入真实驱动 avoidance_node。"""

    def setUp(self):
        ros_stubs.reset()
        self._orig = ros_stubs._Publisher.publish

        def wired(pub_self, msg):
            self._orig(pub_self, msg)
            sub = ros_stubs.SUBSCRIBERS.get(pub_self.topic)
            if sub:
                sub[1](msg)

        ros_stubs._Publisher.publish = wired
        self.node = an.AvoidanceNode()
        self.sc = sc.SelfCheck()
        # selfcheck 不发 /mavros/state，手动给 FCU 连接
        fcu = State()
        fcu.connected = True
        ros_stubs.fire("/mavros/state", fcu)

    def tearDown(self):
        ros_stubs._Publisher.publish = self._orig

    def _run(self, mode, pose=(2.0, 0.0, 1.2), n=70):
        self.sc.obs_mode = mode
        self.sc.state_name = "CROSS_OBSTACLES"
        self.sc.pose_xyz = pose
        self.sc.set_goal(6.0, 0.0, 1.2)
        self.sc.samples = []
        for _ in range(n):
            ros_stubs.advance(0.05)
            ros_stubs.tick_timers()   # 同时触发 selfcheck 输入与节点输出
        return self.sc.samples

    def test_valid_obstacles_detour(self):
        s = self._run("normal")
        self.assertTrue(s, "selfcheck 应回收到 setpoint")
        ok, detail = sc.check_detour(s)
        self.assertTrue(ok, detail)

    def test_valid_empty_flies(self):
        s = self._run("empty")
        ok, detail = sc.check_flies(s)
        self.assertTrue(ok, detail)

    def test_invalid_hovers(self):
        s = self._run("invalid")
        ok, detail = sc.check_hover(s, warmup=0.3)
        self.assertTrue(ok, detail)

    def test_no_service_proxy(self):
        self._run("normal")
        self.assertEqual(ros_stubs.SERVICES, [])

    def _phase(self, mode, n):
        """只切换障碍模式并推进 n 拍，不重发目标/状态，隔离输入恢复因素。"""
        self.sc.obs_mode = mode
        self.sc.samples = []
        for _ in range(n):
            ros_stubs.advance(0.05)
            ros_stubs.tick_timers()
        return self.sc.samples

    def test_input_recovery(self):
        # #46：正常绕行 → valid=false 悬停 → 恢复 valid=true 重新绕行
        s1 = self._run("normal", n=70)
        ok1, d1 = sc.check_detour(s1)
        self.assertTrue(ok1, d1)
        s2 = self._phase("invalid", n=40)
        ok2, d2 = sc.check_hover(s2, warmup=0.3)
        self.assertTrue(ok2, d2)
        s3 = self._phase("normal", n=70)        # 仅障碍恢复，未重发目标
        ok3, d3 = sc.check_detour(s3)
        self.assertTrue(ok3, d3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
