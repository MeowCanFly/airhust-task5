#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上游布局库离线回归（任务 A1 验收项）。

数据源：airhust_complete_mission/scripts/pillar_layouts.json（100 组布局）。
这是**测试数据**，节点运行时不读取其他包的任何文件/常量（仓库规则 3）。
路径解析：环境变量 AIRHUST_PILLAR_LAYOUTS 优先，否则按仓库内相对路径找；
找不到则跳过（干净克隆到别处时不阻塞其他测试）。

坐标换算按 docs/interfaces.md §1：x_map = x_world + 9.5, y_map = y_world + 4。
回归口径与上游 meta.criteria 一致：从 enter_x 的 5 条航线出发，
不碰撞到达 x >= exit_x。墙体/边界使用与节点相同的默认参数。

运行：python3 tests/test_layout_regression.py
"""

import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import ros_stubs  # noqa: E402

ros_stubs.install()
import avoidance_node as an  # noqa: E402  （只为复用默认墙体/边界参数）
from apf_core import ApfController, Obstacle, _wall_distance  # noqa: E402

MAP_DX, MAP_DY = 9.5, 4.0


def find_layouts():
    env = os.environ.get("AIRHUST_PILLAR_LAYOUTS")
    if env:
        return env if os.path.isfile(env) else None
    candidate = os.path.normpath(os.path.join(
        HERE, "..", "..", "airhust_complete_mission", "scripts",
        "pillar_layouts.json"))
    return candidate if os.path.isfile(candidate) else None


def simulate_route(start, goal, obstacles, walls, bounds,
                   dt=0.1, max_time=60.0):
    ctrl = ApfController()
    pos = list(start)
    t = 0.0
    min_pillar = float("inf")
    min_wall = float("inf")
    while t < max_time:
        cmd = ctrl.step(tuple(pos), goal, obstacles, dt,
                        walls=walls, bounds=bounds)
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


class TestLayoutRegression(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        path = find_layouts()
        if path is None:
            raise unittest.SkipTest(
                "未找到上游布局库（设 AIRHUST_PILLAR_LAYOUTS 或在仓库内运行）")
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        cls.meta = data["meta"]
        cls.layouts = data["layouts"]
        cls.walls = an._parse_walls(an.DEFAULT_WALLS)
        cls.bounds = an._parse_bounds(an.DEFAULT_BOUNDS, 0.3)

    def test_all_layouts_all_routes(self):
        enter_x = self.meta["enter_x"] + MAP_DX
        exit_x = self.meta["exit_x"] + MAP_DX
        route_ys = [y + MAP_DY for y in self.meta["route_y"]]
        r = self.meta["pillar_r"]
        h = self.meta["pillar_h"]

        total = 0
        failed = []
        worst_pillar = float("inf")
        worst_wall = float("inf")
        times = []
        for layout in self.layouts:
            obstacles = [Obstacle(x + MAP_DX, y + MAP_DY, 0.0, r, h)
                         for (x, y) in layout["pillars"]]
            for y in route_ys:
                ok, t, mp, mw = simulate_route(
                    (enter_x, y, 1.2), (exit_x, y, 1.2),
                    obstacles, self.walls, self.bounds)
                total += 1
                worst_pillar = min(worst_pillar, mp)
                worst_wall = min(worst_wall, mw)
                if ok:
                    times.append(t)
                else:
                    failed.append((layout["id"], y))

        print("\n布局回归: %d/%d 通过, 柱面最小间距 %.3f m, "
              "墙面最小间距 %.3f m, 平均用时 %.1f s"
              % (total - len(failed), total, worst_pillar, worst_wall,
                 sum(times) / len(times) if times else -1))
        self.assertEqual(failed, [], "存在无法穿越的布局/航线: %s" % failed[:10])
        self.assertGreater(worst_pillar, 0.05, "与柱面间距过小（碰撞风险）")
        self.assertGreater(worst_wall, 0.02, "与墙面间距过小（碰撞风险）")


if __name__ == "__main__":
    unittest.main(verbosity=2)