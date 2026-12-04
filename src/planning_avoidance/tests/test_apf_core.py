#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""apf_core 纯数学单测：不需要 ROS。

运行：python3 tests/test_apf_core.py  或  catkin_make run_tests
"""

import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "scripts"))
from apf_core import (ApfController, ApfParams, Bounds, Obstacle,  # noqa: E402
                      Wall, _wall_distance)


def simulate(ctrl, start, goal, obstacles, dt=0.1, max_time=60.0,
             walls=(), bounds=None, speed_limit=None):
    """简单积分闭环：返回 (是否到达, 用时, 最小柱面距离, 最小墙面距离)。"""
    pos = list(start)
    t = 0.0
    min_pillar = float("inf")
    min_wall = float("inf")
    while t < max_time:
        cmd = ctrl.step(tuple(pos), goal, obstacles, dt, walls=walls,
                        bounds=bounds, speed_limit=speed_limit)
        for ob in obstacles:
            d = math.hypot(pos[0] - ob.x, pos[1] - ob.y) - ob.radius
            if d < min_pillar:
                min_pillar = d
        for w in walls:
            d, _ux, _uy = _wall_distance(pos[0], pos[1], w)
            if d < min_wall:
                min_wall = d
        if cmd.reached:
            return True, t, min_pillar, min_wall
        pos[0] += cmd.vx * dt
        pos[1] += cmd.vy * dt
        pos[2] += cmd.vz * dt
        t += dt
    return False, t, min_pillar, min_wall


def _stall(ctrl, steps, dist=2.0, nearest=0.3, dt=0.1):
    """人为制造"在障碍影响范围内原地踏步"，驱动卡死窗口。"""
    for _ in range(steps):
        ctrl._update_escape(dist, nearest, dt)


class TestAttractive(unittest.TestCase):

    def test_toward_goal(self):
        ctrl = ApfController()
        cmd = ctrl.step((0, 0, 1.2), (5, 0, 1.2), [], 0.1)
        self.assertGreater(cmd.vx, 0.0)
        self.assertAlmostEqual(cmd.vy, 0.0, places=6)

    def test_capped_far_goal(self):
        p = ApfParams(att_max=1.0, v_max=10.0)
        ctrl = ApfController(p)
        cmd = ctrl.step((0, 0, 1.2), (100, 0, 1.2), [], 0.1)
        self.assertLessEqual(math.hypot(cmd.vx, cmd.vy), 1.0 + 1e-9)

    def test_reached_within_tol(self):
        ctrl = ApfController(ApfParams(reach_tol=0.25))
        cmd = ctrl.step((0, 0, 1.2), (0.2, 0.1, 1.2), [], 0.1)
        self.assertTrue(cmd.reached)
        self.assertEqual((cmd.vx, cmd.vy, cmd.vz), (0.0, 0.0, 0.0))

    def test_empty_obstacles_straight(self):
        ok, t, _mp, _mw = simulate(ApfController(), (0, 0, 1.2),
                                   (5, 0, 1.2), [])
        self.assertTrue(ok)
        self.assertLess(t, 15.0)


class TestRepulsive(unittest.TestCase):

    def setUp(self):
        self.ob = Obstacle(2.0, 0.0, 0.0, 0.1, 1.5)

    def test_pushes_away(self):
        ctrl = ApfController()
        cmd = ctrl.step((1.5, 0.0, 1.2), (5, 0, 1.2), [self.ob], 0.1)
        # 柱子在正前方：斥力向后，合力应明显小于无障碍情形
        free = ApfController().step((1.5, 0.0, 1.2), (5, 0, 1.2), [], 0.1)
        self.assertLess(cmd.vx, free.vx)

    def test_zero_beyond_rho0(self):
        ctrl = ApfController(ApfParams(rho0=1.2))
        cmd = ctrl.step((0.0, 0.0, 1.2), (5, 0, 1.2), [self.ob], 0.1)
        free = ApfController().step((0.0, 0.0, 1.2), (5, 0, 1.2), [], 0.1)
        self.assertAlmostEqual(cmd.vx, free.vx, places=9)

    def test_capped_near_surface(self):
        p = ApfParams(rep_max=1.5)
        ctrl = ApfController(p)
        cmd = ctrl.step((2.11, 0.0, 1.2), (0, 0, 1.2), [self.ob], 0.1)
        self.assertTrue(math.isfinite(cmd.vx))
        self.assertLessEqual(abs(cmd.force_x), p.rep_max + p.att_max + 1e-6)

    def test_no_repulsion_above_pillar(self):
        ctrl = ApfController()
        cmd = ctrl.step((2.0, 0.0, 2.0), (5, 0, 2.0), [self.ob], 0.1)
        free = ApfController().step((2.0, 0.0, 2.0), (5, 0, 2.0), [], 0.1)
        self.assertAlmostEqual(cmd.vx, free.vx, places=9)

    def test_z_overlap_margin(self):
        p = ApfParams(z_margin=0.15)
        ctrl = ApfController(p)
        # 柱顶 1.5 + 余量 0.15 = 1.65，z=1.6 仍算重叠
        cmd = ctrl.step((1.5, 0.0, 1.6), (5, 0, 1.6), [self.ob], 0.1)
        free = ApfController().step((1.5, 0.0, 1.6), (5, 0, 1.6), [], 0.1)
        self.assertLess(cmd.vx, free.vx)


class TestVelocity(unittest.TestCase):

    def test_horizontal_limit(self):
        p = ApfParams(v_max=0.8, att_max=100.0, k_att=100.0)
        cmd = ApfController(p).step((0, 0, 1.2), (50, 0, 1.2), [], 0.1)
        self.assertLessEqual(math.hypot(cmd.vx, cmd.vy), 0.8 + 1e-9)

    def test_speed_limit_override(self):
        p = ApfParams(v_max=0.8, att_max=100.0, k_att=100.0)
        cmd = ApfController(p).step((0, 0, 1.2), (50, 0, 1.2), [], 0.1,
                                    speed_limit=0.3)
        self.assertLessEqual(math.hypot(cmd.vx, cmd.vy), 0.3 + 1e-9)

    def test_vz_limit(self):
        p = ApfParams(vz_max=0.4, k_pz=10.0)
        cmd = ApfController(p).step((0, 0, 0.0), (0, 0, 5.0), [], 0.1)
        self.assertLessEqual(abs(cmd.vz), 0.4 + 1e-9)

    def test_dt_zero_guard(self):
        cmd = ApfController().step((0, 0, 1.2), (5, 0, 1.2), [], 0.0)
        self.assertTrue(math.isfinite(cmd.vx))


class TestNearRangeSafety(unittest.TestCase):
    """#80：近距柱体必须进入制动安全层，不能只靠 APF 参数碰巧减速。"""

    def test_pillar_at_03m_center_distance_brakes(self):
        # 半径 0.1 m，中心距 0.3 m：柱面仅 0.2 m，已进入 iris 碰撞包络。
        ob = Obstacle(0.3, 0.0, 0.0, 0.1, 1.5)
        cmd = ApfController().step((0.0, 0.0, 1.2), (5.0, 0.0, 1.2),
                                   [ob], 1.0 / 30.0)
        self.assertLessEqual(math.hypot(cmd.vx, cmd.vy), 0.15 + 1e-9)
        self.assertLessEqual(cmd.vx, 0.0)  # 无障碍时应为 +0.8 m/s

    def test_center_inside_collision_envelope_never_moves_inward(self):
        ob = Obstacle(0.05, 0.0, 0.0, 0.1, 1.5)
        cmd = ApfController().step((0.0, 0.0, 1.2), (5.0, 0.0, 1.2),
                                   [ob], 1.0 / 30.0)
        inward_speed = -cmd.vx
        self.assertLessEqual(inward_speed, 0.0)
        self.assertAlmostEqual(math.hypot(cmd.vx, cmd.vy), 0.0, places=9)

    def test_radius_changes_surface_clearance(self):
        # 同一中心距下，粗柱的柱面更近，必须比细柱更早进入硬制动。
        goal = (5.0, 0.0, 1.2)
        pos = (0.0, 0.0, 1.2)
        wide = Obstacle(0.6, 0.0, 0.0, 0.3, 1.5)
        narrow = Obstacle(0.6, 0.0, 0.0, 0.01, 1.5)
        wide_cmd = ApfController().step(pos, goal, [wide], 1.0 / 30.0)
        narrow_cmd = ApfController().step(pos, goal, [narrow], 1.0 / 30.0)
        self.assertLessEqual(
            math.hypot(wide_cmd.vx, wide_cmd.vy), 0.15 + 1e-9)
        self.assertLessEqual(wide_cmd.vx, 0.0)
        self.assertGreater(
            math.hypot(narrow_cmd.vx, narrow_cmd.vy),
            math.hypot(wide_cmd.vx, wide_cmd.vy) + 1e-9)


class TestTangential(unittest.TestCase):

    def test_side_pillar_not_deflected(self):
        # 柱子在正侧方（不在前进方向上）：只有法向斥力，不应叠加切向力。
        # 注意速度归一化会把 y 向斥力耦合进 vx，所以直接检查力的 x 分量。
        ob = Obstacle(2.0, 0.55, 0.0, 0.1, 1.5)
        ctrl = ApfController()
        cmd = ctrl.step((2.0, 0.0, 1.2), (5, 0, 1.2), [ob], 0.1)
        self.assertAlmostEqual(cmd.force_x, 1.0, places=9)  # 纯引力，无切向
        self.assertLess(cmd.force_y, 0.0)  # 法向斥力推离柱子（-y）

    def test_gap_between_two_pillars(self):
        # 两根柱子夹一条缝，目标在缝后：必须穿缝而不是死锁
        obs = [Obstacle(2.0, 0.55, 0.0, 0.1, 1.5),
               Obstacle(2.0, -0.55, 0.0, 0.1, 1.5)]
        ok, t, mp, _mw = simulate(ApfController(), (0, 0, 1.2),
                                  (5, 0, 1.2), obs, max_time=40.0)
        self.assertTrue(ok, "两柱夹缝应能穿过")
        self.assertGreater(mp, 0.05)


class TestEscape(unittest.TestCase):

    def test_stall_triggers_escape(self):
        ctrl = ApfController(ApfParams(stuck_time=1.0))
        _stall(ctrl, 12, dist=2.0, nearest=0.3, dt=0.1)
        self.assertGreater(ctrl._escape_left, 0.0)
        self.assertEqual(ctrl.escape_count, 1)

    def test_progress_no_escape(self):
        ctrl = ApfController(ApfParams(stuck_time=1.0))
        for i in range(20):
            ctrl._update_escape(2.0 - 0.1 * i, 0.3, 0.1)
        self.assertEqual(ctrl.escape_count, 0)

    def test_far_from_obstacles_no_escape(self):
        ctrl = ApfController(ApfParams(stuck_time=1.0))
        _stall(ctrl, 30, dist=2.0, nearest=5.0, dt=0.1)
        self.assertEqual(ctrl.escape_count, 0)

    def test_escape_expires_and_sign_flips(self):
        p = ApfParams(stuck_time=0.5, escape_time=0.5)
        ctrl = ApfController(p)
        sign0 = ctrl._sign
        _stall(ctrl, 6, dt=0.1)
        self.assertEqual(ctrl._sign, -sign0)
        _stall(ctrl, 10, dt=0.1)   # 逃逸耗尽
        self.assertEqual(ctrl._escape_left, 0.0)

    def test_reset_clears_escape(self):
        ctrl = ApfController(ApfParams(stuck_time=0.5))
        _stall(ctrl, 8, dt=0.1)
        self.assertGreater(ctrl._escape_left, 0.0)
        ctrl.reset()
        self.assertEqual(ctrl._escape_left, 0.0)
        self.assertIsNone(ctrl._stuck_ref)

    def test_collinear_pillar_eventually_passed(self):
        # 目标-无人机-柱子完全共线（经典局部极小），靠逃逸绕过去
        ob = Obstacle(2.0, 0.0, 0.0, 0.1, 1.5)
        ok, _t, mp, _mw = simulate(ApfController(), (0, 0, 1.2),
                                   (5, 0, 1.2), [ob], max_time=60.0)
        self.assertTrue(ok, "共线死锁应被逃逸机制破除")
        self.assertGreater(mp, 0.05)


class TestWalls(unittest.TestCase):

    def test_distance_outside(self):
        w = Wall(2.0, 4.0, -0.1, 0.1)
        d, ux, uy = _wall_distance(3.0, -1.0, w)
        self.assertAlmostEqual(d, 0.9, places=6)
        self.assertAlmostEqual(ux, 0.0, places=6)
        self.assertAlmostEqual(uy, -1.0, places=6)

    def test_distance_inside_shallowest(self):
        w = Wall(2.0, 4.0, -0.1, 0.1)
        d, ux, uy = _wall_distance(2.05, 0.0, w)
        self.assertEqual(d, 0.0)
        self.assertAlmostEqual(ux, -1.0, places=6)  # 沿最浅穿透轴推出
        self.assertAlmostEqual(uy, 0.0, places=6)

    def test_repulsion_from_wall(self):
        w = Wall(2.0, 4.0, -0.1, 0.1)
        ctrl = ApfController()
        cmd = ctrl.step((3.0, -0.6, 1.2), (3.0, -3.0, 1.2), [], 0.1,
                        walls=[w])
        self.assertLess(cmd.vy, 0.0)  # 背离墙（-y）飞，但被墙斥力减速/反向
        blocked = ctrl.step((3.0, -0.6, 1.2), (3.0, 3.0, 1.2), [], 0.1,
                            walls=[w])
        self.assertLess(blocked.vy, 0.3)  # 朝墙飞被顶住

    def test_above_wall_no_repulsion(self):
        w = Wall(2.0, 4.0, -0.1, 0.1, 0.0, 2.0)
        ctrl = ApfController()
        cmd = ctrl.step((3.0, 0.0, 2.5), (3.0, 3.0, 2.5), [], 0.1, walls=[w])
        free = ApfController().step((3.0, 0.0, 2.5), (3.0, 3.0, 2.5), [], 0.1)
        self.assertAlmostEqual(cmd.vy, free.vy, places=9)

    def test_go_around_wall_end(self):
        # 有限长墙挡在正前方：应沿墙滑到端头绕过去
        w = Wall(2.0, 4.0, -0.1, 0.1, 0.0, 2.0)
        ok, _t, _mp, mw = simulate(ApfController(), (3.0, -1.0, 1.2),
                                   (3.0, 1.0, 1.2), [], walls=[w],
                                   max_time=90.0)
        self.assertTrue(ok, "应绕过墙端到达目标")
        self.assertGreater(mw, 0.02)


class TestGnronGateReachability(unittest.TestCase):
    """#11 首门对齐：目标贴近静态墙时经典 APF 卡在伪平衡点，GNRON 修复后可达。

    场景取自 seed 42 联合复飞 73.634 s：位姿 (7.871,1.876,1.534)，
    目标 (7.860,1.500,1.600)，正侧墙 wall_door_ring map x[7.5,11.5] y[0.9,1.1]。
    目标 y=1.5 距墙缘 y=1.1 仅 0.4 m，落在 rho0=1.2 斥力区内，经典 APF 的
    墙斥力(+y)抵消目标引力(-y)，横向指令≈0，水平误差卡在 ~0.38 m>0.25 阈值。
    """
    WALL = Wall(7.5, 11.5, 0.9, 1.1, 0.0, 2.0)
    START = (7.871, 1.876, 1.534)
    GOAL = (7.860, 1.500, 1.600)

    def test_classic_force_balance_trap(self):
        # rep_goal_decay=0：经典 APF 单步横向力≈0（墙斥力顶住引力），复现 #11
        ctrl = ApfController(ApfParams(rep_goal_decay=0.0))
        cmd = ctrl.step(self.START, self.GOAL, [], 0.033,
                        walls=[self.WALL], speed_limit=0.3)
        self.assertLess(abs(cmd.vy), 0.01, "经典 APF 横向指令应被墙斥力顶到≈0")

    def test_gnron_single_step_converges(self):
        # 默认 rep_goal_decay=2：同输入单步即朝目标收敛（-y）
        cmd = ApfController().step(self.START, self.GOAL, [], 0.033,
                                   walls=[self.WALL], speed_limit=0.3)
        self.assertLess(cmd.vy, -0.2, "GNRON 修复后应朝目标收敛")

    def test_gnron_reaches_gate_target(self):
        ctrl = ApfController()
        ok, _t, _mp, mw = simulate(ctrl, self.START, self.GOAL, [],
                                   walls=[self.WALL], speed_limit=0.3,
                                   max_time=30.0)
        self.assertTrue(ok, "GNRON 修复后应到达首门对齐目标（reach_tol 内）")
        self.assertGreater(mw, 0.3, "到位过程仍与墙保持安全间距")

    def test_far_goal_repulsion_unchanged(self):
        # dist>=rho0 时因子=1：远处目标斥力与经典 APF 完全一致（柱区避障不受影响）
        w = Wall(2.0, 4.0, -0.1, 0.1, 0.0, 2.0)
        pos = (3.0, -0.6, 1.2); goal = (3.0, -3.0, 1.2)  # dist 2.4 > rho0
        gnron = ApfController().step(pos, goal, [], 0.1, walls=[w])
        classic = ApfController(ApfParams(rep_goal_decay=0.0)).step(
            pos, goal, [], 0.1, walls=[w])
        self.assertAlmostEqual(gnron.vx, classic.vx, places=9)
        self.assertAlmostEqual(gnron.vy, classic.vy, places=9)


class TestGateCrossWallReachability(unittest.TestCase):
    """#11 首门穿越：目标在开口中心 y=1.5、门平面 x≈8.51。机体须以
    y∈[1.335,1.765]（开口 y[1.1,2.0] 内缩 iris 碰撞盒半宽 0.235）越门，
    否则碰撞盒撞门墙边缘、真值 x 物理停滞（VM seed 42 卡 x≈8.27）。

    经典 APF（decay=0）墙斥力把机体顶在 y≈1.877 横向伪平衡（开口上缘外），
    越门时 y=1.870>1.765 撞缘；按目标-墙表面邻近度衰减墙斥力后 y 收敛 1.665，
    越门 y=1.680 净空。柱子仍按机体-目标距离衰减，避障间距不变。
    """
    WALL = Wall(7.5, 11.5, 0.9, 1.1, 0.0, 2.0)
    START = (7.90, 1.70, 1.60)
    GOAL = (9.34, 1.50, 1.00)
    PLANE = 8.51
    EDGE_HI = 2.0 - 0.235   # 1.765：碰撞盒上缘不越开口上缘
    EDGE_LO = 1.1 + 0.235   # 1.335：碰撞盒下缘不越墙顶

    def _cross_y(self, ctrl):
        pos = list(self.START)
        dt = 0.05
        yc = None
        cmd = None
        for _ in range(800):
            cmd = ctrl.step(tuple(pos), self.GOAL, [], dt,
                            walls=[self.WALL], speed_limit=0.3)
            px = pos[0]
            if cmd.reached:
                break
            pos[0] += cmd.vx * dt
            pos[1] += cmd.vy * dt
            pos[2] += cmd.vz * dt
            if yc is None and px < self.PLANE <= pos[0]:
                yc = pos[1]
        return yc, pos, cmd.reached

    def test_classic_traps_at_opening_edge(self):
        # decay=0：横向卡在开口上缘外的伪平衡，到不了开口中心目标
        _yc, pos, ok = self._cross_y(ApfController(ApfParams(rep_goal_decay=0.0)))
        self.assertFalse(ok, "经典 APF 应卡在开口边缘伪平衡、到不了目标")
        self.assertGreater(pos[1], self.EDGE_HI, "经典 APF 横向平衡应贴在开口上缘外")

    def test_fix_crosses_within_opening(self):
        # 默认 decay=2：越门平面时碰撞盒完整落在开口内（净空上下缘）
        yc, _pos, _ok = self._cross_y(ApfController())
        self.assertIsNotNone(yc, "修复后应越过门平面")
        self.assertLess(yc, self.EDGE_HI, "越门时碰撞盒上缘须净空开口上缘")
        self.assertGreater(yc, self.EDGE_LO, "越门时碰撞盒下缘须净空墙顶")

    def test_fix_reaches_beyond_gate(self):
        ok, _t, _mp, mw = simulate(ApfController(), self.START, self.GOAL, [],
                                   walls=[self.WALL], speed_limit=0.3,
                                   max_time=40.0)
        self.assertTrue(ok, "修复后应到达门外目标")
        self.assertGreater(mw, 0.3, "越门过程仍与墙保持安全间距")


class TestReachTolZ(unittest.TestCase):
    """#11 首门对齐到点口径互锁：水平已到位（误差 0.054 m）但 z 误差 0.215 m 时，
    原三维 reach_tol=0.25 判 dist=0.222<0.25 即到点停 vz，集成状态机要 z≤0.15
    才进 GATE_CROSS，两侧互锁机体不动。到点判据拆水平/高度分量后 z 继续收敛。
    """
    GOAL = (7.86, 1.50, 1.60)
    START = (7.914, 1.50, 1.385)   # 水平误差 0.054，z 误差 0.215

    def test_loose_z_reproduces_truncation(self):
        # reach_tol_z 放宽到 0.25（近似原三维判据）：水平到位即判到点、z 被截断
        cmd = ApfController(ApfParams(reach_tol_z=0.25)).step(
            self.START, self.GOAL, [], 0.033)
        self.assertTrue(cmd.reached, "宽高度容差应复现到点截断")
        self.assertEqual(cmd.vz, 0.0, "截断后 z 速度归零、不再收敛")

    def test_fix_continues_z_convergence(self):
        # 默认 reach_tol_z=0.10：z 误差 0.215 未到点，继续输出 vz 收敛
        cmd = ApfController().step(self.START, self.GOAL, [], 0.033)
        self.assertFalse(cmd.reached, "z 误差 0.215>0.10 不应判到点")
        self.assertGreater(cmd.vz, 0.0, "应继续向上收敛 z")

    def test_fix_reached_after_z_converges(self):
        # 闭环：z 收敛到 ≤0.10 后才判到点
        ok, _t, _mp, _mw = simulate(ApfController(), self.START, self.GOAL, [],
                                    dt=0.05, max_time=20.0)
        self.assertTrue(ok, "修复后应闭环收敛到点")

    def test_horizontal_tol_unchanged(self):
        # 水平容差仍 0.25：水平误差 0.24、z 已到位 → 到点；0.26 → 未到点
        cmd = ApfController().step((7.86 + 0.24, 1.50, 1.60), self.GOAL, [], 0.033)
        self.assertTrue(cmd.reached, "水平 0.24≤0.25 且 z 到位应判到点")
        cmd2 = ApfController().step((7.86 + 0.26, 1.50, 1.60), self.GOAL, [], 0.033)
        self.assertFalse(cmd2.reached, "水平 0.26>0.25 不应判到点")


class TestBounds(unittest.TestCase):

    def test_push_inward_near_edge(self):
        b = Bounds(-0.5, 16.5, -4.0, 4.0, margin=0.3)
        ctrl = ApfController()
        cmd = ctrl.step((-0.4, 0.0, 1.2), (-0.4, -2.0, 1.2), [], 0.1,
                        bounds=b)
        self.assertGreater(cmd.force_x, 0.0)  # 左边界向内（+x）推

    def test_no_force_well_inside(self):
        b = Bounds(-0.5, 16.5, -4.0, 4.0, margin=0.3)
        ctrl = ApfController()
        cmd = ctrl.step((5.0, 0.0, 1.2), (8.0, 0.0, 1.2), [], 0.1, bounds=b)
        free = ApfController().step((5.0, 0.0, 1.2), (8.0, 0.0, 1.2), [], 0.1)
        self.assertAlmostEqual(cmd.vx, free.vx, places=9)

    def test_bounds_force_capped(self):
        b = Bounds(-0.5, 16.5, -4.0, 4.0, margin=0.3)
        p = ApfParams(bounds_gain=100.0, bounds_max=0.8)
        cmd = ApfController(p).step((-0.5, 0.0, 1.2), (-0.5, -2.0, 1.2),
                                    [], 0.1, bounds=b)
        self.assertLessEqual(cmd.force_x, 0.8 + 1e-9)


class TestRandomLayouts(unittest.TestCase):
    """离线回归（小规模）：随机柱列必须可穿越且不碰柱。

    区域取自上游布局库 meta（world 系 x[-8.6,-5.6], y[-3.4,-0.4]），
    按契约换算到 map：x+9.5, y+4。完整 100 布局回归见
    test_layout_regression.py。
    """

    def test_seeded_layouts(self):
        rng = random.Random(20261201)
        passed = 0
        worst = float("inf")
        # 3×3 网格抖动布点（间距>=1.0，与上游 meta.min_center_gap 一致）。
        # 不用纯拒绝采样：3×3 区域放 8 根接近饱和，拒绝采样会近似死循环。
        grid = [(x, y) for x in (1.2, 2.4, 3.6) for y in (0.9, 2.1, 3.3)]
        for trial in range(20):
            spots = grid[:]
            rng.shuffle(spots)
            pillars = [Obstacle(x + rng.uniform(-0.08, 0.08),
                                y + rng.uniform(-0.08, 0.08),
                                0.0, 0.1, 1.5)
                       for (x, y) in spots[:8]]
            ok, _t, mp, _mw = simulate(
                ApfController(), (-0.3, 2.0, 1.2), (6.9, 2.0, 1.2),
                pillars, max_time=60.0)
            if ok:
                passed += 1
            worst = min(worst, mp)
        self.assertEqual(passed, 20, "随机柱列应全部可穿越")
        self.assertGreater(worst, 0.05, "与柱面最小间距应 > 0.05 m")


if __name__ == "__main__":
    unittest.main(verbosity=2)
