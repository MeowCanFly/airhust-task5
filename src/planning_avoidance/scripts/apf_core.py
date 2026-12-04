#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""人工势场（APF）核心算法：纯数学，不 import rospy / numpy / 任何其他包。

约定与 docs/interfaces.md v1 一致：
  - 坐标一律 MAVROS map 系（ENU，原点起飞点 H），单位米、弧度、秒
  - 圆柱障碍（柱子）来自 /pointcloud/obstacles；墙体与场地边界由本包参数配置
    （契约 §6：静态墙体和场地边界由 planning_avoidance 负责）
  - 本模块不做任何 ROS 消息转换，方便单元测试与离线回归

算法要点：
  1. 引力：指向目标，局部线性、远处限幅（att_max）。
  2. 斥力：柱子按到柱面距离、墙体按到盒面距离，经典 APF 形式
     eta * (1/d - 1/rho0) / d^2，截断到 rep_max，防止贴近时数值爆炸。
  3. 边界：距场地边界小于 bounds_margin 时产生向内的线性回复力。
  4. 切向力：把目标方向投影到垂直于斥力轴的方向，选"更靠近目标"的一侧绕行，
     破除引力-斥力共线的局部极小；只对前进方向上的障碍生效。
  5. 卡死逃逸：stuck_time 窗口内到目标距离没有实质缩短且仍在障碍影响范围内，
     就翻转退化切向方向、放大切向增益并临时减弱斥力，持续 escape_time 秒。
  6. 高度：柱顶/墙顶以上不产生斥力（z 重叠判定），z 速度单独限幅。
"""

import math

__all__ = ["Obstacle", "Wall", "Bounds", "ApfParams", "Command", "ApfController"]


class Obstacle(object):
    """竖直圆柱障碍：center 为底面中心（map 系）。"""

    __slots__ = ("x", "y", "z", "radius", "height")

    def __init__(self, x, y, z, radius, height):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)
        self.radius = float(radius)
        self.height = float(height)

    def __repr__(self):
        return "Obstacle(x=%.2f, y=%.2f, z=%.2f, r=%.2f, h=%.2f)" % (
            self.x, self.y, self.z, self.radius, self.height)


class Wall(object):
    """轴对齐静态墙体（map 系长方体）。"""

    __slots__ = ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax")

    def __init__(self, xmin, xmax, ymin, ymax, zmin=0.0, zmax=2.0):
        self.xmin = float(xmin)
        self.xmax = float(xmax)
        self.ymin = float(ymin)
        self.ymax = float(ymax)
        self.zmin = float(zmin)
        self.zmax = float(zmax)

    def __repr__(self):
        return "Wall(x[%.2f,%.2f], y[%.2f,%.2f], z[%.2f,%.2f])" % (
            self.xmin, self.xmax, self.ymin, self.ymax, self.zmin, self.zmax)


class Bounds(object):
    """场地边界（map 系）。margin 内产生向内回复力，节点另做硬夹取。"""

    __slots__ = ("xmin", "xmax", "ymin", "ymax", "margin")

    def __init__(self, xmin, xmax, ymin, ymax, margin=0.3):
        self.xmin = float(xmin)
        self.xmax = float(xmax)
        self.ymin = float(ymin)
        self.ymax = float(ymax)
        self.margin = float(margin)


class ApfParams(object):
    """势场参数，全部可从 rospy 私参覆盖（见 README 参数表）。"""

    def __init__(self,
                 k_att=1.0,
                 att_max=1.0,
                 v_max=0.8,
                 vz_max=0.4,
                 k_pz=1.0,
                 rho0=1.2,
                 eta=0.5,
                 rep_max=1.5,
                 k_tan=0.6,
                 tan_band=1.0,
                 tan_align=0.15,
                 z_margin=0.15,
                 reach_tol=0.25,
                 reach_tol_z=0.10,
                 body_half_width=0.235,
                 near_stop_surface=0.10,
                 near_slow_surface=0.65,
                 near_stop_speed=0.15,
                 min_surface=0.05,
                 stuck_time=3.0,
                 stuck_eps=0.15,
                 escape_time=1.5,
                 escape_gain=2.5,
                 escape_rep_scale=0.5,
                 bounds_gain=1.0,
                 bounds_max=0.8,
                 wall_slide_gain=1.2,
                 rep_goal_decay=2.0):
        # 引力
        self.k_att = float(k_att)          # 引力增益
        self.att_max = float(att_max)      # 引力幅值上限
        # 速度
        self.v_max = float(v_max)          # 水平合速度上限 m/s
        self.vz_max = float(vz_max)        # 垂直速度上限 m/s
        self.k_pz = float(k_pz)            # 高度比例增益
        # 斥力（柱子与墙体共用影响半径）
        self.rho0 = float(rho0)            # 斥力影响半径（到表面）m
        self.eta = float(eta)              # 斥力增益
        self.rep_max = float(rep_max)      # 单障碍斥力幅值上限
        # 切向 / 逃逸
        self.k_tan = float(k_tan)          # 切向增益（相对斥力幅值）
        self.tan_band = float(tan_band)    # 切向力生效的表面距离 m
        self.tan_align = float(tan_align)  # 只对"在前进方向上"的障碍加切向力
        self.z_margin = float(z_margin)    # z 重叠判定的余量 m
        self.reach_tol = float(reach_tol)  # 水平到点判定容差 m
        # 高度到点容差，独立于水平 reach_tol。到点须"水平≤reach_tol 且 |ez|≤reach_tol_z"。
        # 防三维到点判据在水平已到位时截断 z 收敛：#11 首门对齐水平误差 0.054 m、
        # z 误差 0.215 m 时三维 dist=0.222<0.25 即判到点停 vz，而集成状态机要 z≤0.15
        # 才进 GATE_CROSS，两侧互锁致机体不动。默认 0.10 紧于集成高度容差留裕度。
        self.reach_tol_z = float(reach_tol_z)
        # 近距安全层（#80）：先算到柱面距离，再扣机体碰撞盒半宽。
        # body_half_width 与 README 中 iris 碰撞盒半宽 0.235 m 一致；按径向
        # 半宽近似。near_*_surface 均指"机体包络到柱面"的净距。
        self.body_half_width = max(0.0, float(body_half_width))
        self.near_stop_surface = max(0.0, float(near_stop_surface))
        self.near_slow_surface = max(
            self.near_stop_surface, float(near_slow_surface))
        self.near_stop_speed = max(0.0, float(near_stop_speed))
        self.min_surface = float(min_surface)  # 表面距离下限，防除零
        self.stuck_time = float(stuck_time)    # 卡死判定的时间窗口 s
        self.stuck_eps = float(stuck_eps)      # 窗口内最小前进量 m
        self.escape_time = float(escape_time)  # 逃逸持续时间 s
        self.escape_gain = float(escape_gain)  # 逃逸期间切向增益倍数
        self.escape_rep_scale = float(escape_rep_scale)  # 逃逸期间斥力缩放
        # 场地边界
        self.bounds_gain = float(bounds_gain)  # 边界回复力增益
        self.bounds_max = float(bounds_max)    # 单边边界回复力上限
        # 墙体绕行：沿墙滑动力 = wall_slide_gain * att_max。
        # 必须 > att_max：引力沿墙分量最大为 att_max，恒定滑动力才能保证
        # 一直滑到墙端，而不是停在"引力沿墙分量=滑动力"的伪平衡点。
        self.wall_slide_gain = float(wall_slide_gain)
        # GNRON（目标近障碍不可达）修复：斥力随目标邻近度衰减。
        # 柱子：因子 min(1,(dist_ag/rho0)^decay)，dist_ag 为机体到目标三维距离，
        #   目标远柱时不衰减，保留经典避障间距。
        # 墙体：因子 min(1,(d_goal_wall/rho0)^decay)，d_goal_wall 为目标到墙盒面距离，
        #   目标贴近墙时强衰减该墙斥力，破除"目标在开口中心、机体被顶在开口边缘"
        #   的横向伪平衡（#11 首门穿越 y 卡 ~1.9 m 撞门墙边缘、真值 x 停滞）。
        # rep_goal_decay=0 关闭该衰减（退回纯经典 APF）。
        self.rep_goal_decay = float(rep_goal_decay)

    def copy(self):
        return ApfParams(**self.as_dict())

    def as_dict(self):
        return {
            "k_att": self.k_att, "att_max": self.att_max,
            "v_max": self.v_max, "vz_max": self.vz_max, "k_pz": self.k_pz,
            "rho0": self.rho0, "eta": self.eta, "rep_max": self.rep_max,
            "k_tan": self.k_tan, "tan_band": self.tan_band,
            "tan_align": self.tan_align,
            "z_margin": self.z_margin, "reach_tol": self.reach_tol,
            "reach_tol_z": self.reach_tol_z,
            "body_half_width": self.body_half_width,
            "near_stop_surface": self.near_stop_surface,
            "near_slow_surface": self.near_slow_surface,
            "near_stop_speed": self.near_stop_speed,
            "min_surface": self.min_surface,
            "stuck_time": self.stuck_time, "stuck_eps": self.stuck_eps,
            "escape_time": self.escape_time, "escape_gain": self.escape_gain,
            "escape_rep_scale": self.escape_rep_scale,
            "bounds_gain": self.bounds_gain, "bounds_max": self.bounds_max,
            "wall_slide_gain": self.wall_slide_gain,
            "rep_goal_decay": self.rep_goal_decay,
        }


class Command(object):
    """一步控制输出（map 系 ENU 速度）。"""

    __slots__ = ("vx", "vy", "vz", "reached", "nearest_surface",
                 "escape_active", "force_x", "force_y", "distance")

    def __init__(self, vx=0.0, vy=0.0, vz=0.0, reached=False,
                 nearest_surface=float("inf"), escape_active=False,
                 force_x=0.0, force_y=0.0, distance=float("inf")):
        self.vx = vx
        self.vy = vy
        self.vz = vz
        self.reached = reached
        self.nearest_surface = nearest_surface
        self.escape_active = escape_active
        self.force_x = force_x
        self.force_y = force_y
        self.distance = distance

    def __repr__(self):
        return ("Command(vx=%.3f, vy=%.3f, vz=%.3f, reached=%s, "
                "nearest=%.2f, escape=%s)" % (
                    self.vx, self.vy, self.vz, self.reached,
                    self.nearest_surface, self.escape_active))


def _clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def _wall_distance(x, y, wall):
    """点到墙盒 XY 截面的距离与外法向。

    返回 (dist, ux, uy)：dist 为到盒面距离（盒内为 0），
    (ux, uy) 为从盒面指向该点的单位向量（盒内取最小穿透轴的外向）。
    """
    nx = _clamp(x, wall.xmin, wall.xmax)
    ny = _clamp(y, wall.ymin, wall.ymax)
    dx = x - nx
    dy = y - ny
    d = math.hypot(dx, dy)
    if d > 1e-9:
        return d, dx / d, dy / d
    # 点在盒内：沿穿透最浅的轴推出去
    pens = ((x - wall.xmin, -1.0, 0.0),
            (wall.xmax - x, 1.0, 0.0),
            (y - wall.ymin, 0.0, -1.0),
            (wall.ymax - y, 0.0, 1.0))
    best = min(pens, key=lambda item: item[0])
    return 0.0, best[1], best[2]


def _segment_hits_wall(x0, y0, x1, y1, wall):
    """无人机→目标的直线段是否穿过墙盒 XY 截面（2D slab 法）。

    只有真正挡路时才需要绕行；已经绕到墙另一端/同侧时不得再施加滑动力，
    否则会在目标附近被滑动力推来推去不收敛。
    """
    tmin, tmax = 0.0, 1.0
    for (p0, p1, lo, hi) in ((x0, x1, wall.xmin, wall.xmax),
                             (y0, y1, wall.ymin, wall.ymax)):
        d = p1 - p0
        if abs(d) < 1e-12:
            if p0 < lo or p0 > hi:
                return False
            continue
        t1 = (lo - p0) / d
        t2 = (hi - p0) / d
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin = t1
        if t2 < tmax:
            tmax = t2
        if tmin > tmax:
            return False
    return True


class ApfController(object):
    """带状态的人工势场控制器（卡死检测 / 逃逸方向）。"""

    def __init__(self, params=None):
        self.p = params if params is not None else ApfParams()
        self._sign = 1.0            # 退化切向方向：+1 为斥力方向的左法向
        self._escape_left = 0.0     # 剩余逃逸时间
        self._stuck_t = 0.0         # 当前判定窗口已累计时间
        self._stuck_ref = None      # 窗口起点的到目标距离
        self._escape_count = 0      # 逃逸触发次数（诊断用）

    # ---------- 对外 ----------

    def reset(self):
        """目标/状态切换或到达后清零内部状态，避免带上一次的卡死记忆。"""
        self._sign = 1.0
        self._escape_left = 0.0
        self._stuck_t = 0.0
        self._stuck_ref = None

    def step(self, pos, goal, obstacles, dt, walls=(), bounds=None,
             speed_limit=None):
        """推进一步。

        pos/goal: (x, y, z) 三元组，map 系
        obstacles: Obstacle 列表（可以为空）
        walls: Wall 列表（本包参数配置的静态墙体）
        bounds: Bounds 或 None（场地边界回复力）
        speed_limit: 本步水平速度上限（低速状态用），None 用 p.v_max
        dt: 距上一步的秒数，必须 > 0
        """
        p = self.p
        if dt <= 0.0:
            dt = 1e-3

        ex = goal[0] - pos[0]
        ey = goal[1] - pos[1]
        ez = goal[2] - pos[2]
        dist = math.sqrt(ex * ex + ey * ey + ez * ez)

        if math.hypot(ex, ey) <= p.reach_tol and abs(ez) <= p.reach_tol_z:
            self.reset()
            return Command(reached=True, distance=dist)

        ax, ay = self._attractive(ex, ey)
        rx, ry, nearest = self._repulsive(pos, goal, obstacles, walls)
        bx, by = self._bounds_force(pos, bounds)
        fx = ax + rx + bx
        fy = ay + ry + by

        v_limit = p.v_max if speed_limit is None else min(p.v_max, speed_limit)
        speed = math.hypot(fx, fy)
        if speed < 1e-9:
            vx, vy = 0.0, 0.0
        else:
            v = min(speed, v_limit)
            vx = fx / speed * v
            vy = fy / speed * v
        vx, vy = self._limit_near_pillar(vx, vy, pos, obstacles, v_limit)

        vz = _clamp(p.k_pz * ez, -p.vz_max, p.vz_max)

        escape = self._escape_left > 0.0
        cmd = Command(vx=vx, vy=vy, vz=vz, reached=False,
                      nearest_surface=nearest, escape_active=escape,
                      force_x=fx, force_y=fy, distance=dist)
        self._update_escape(dist, nearest, dt)
        return cmd

    # ---------- 内部：力 ----------

    def _attractive(self, ex, ey):
        p = self.p
        d = math.hypot(ex, ey)
        if d < 1e-9:
            return 0.0, 0.0
        mag = min(p.k_att * d, p.att_max)
        return mag * ex / d, mag * ey / d

    def _nearest_pillar_clearance(self, pos, obstacles):
        """返回当前高度重叠的最近柱子 (表面距离, 外法向, 中心距离)。"""
        p = self.p
        z = pos[2]
        best = None
        for ob in obstacles:
            if z > ob.z + ob.height + p.z_margin:
                continue
            if z < ob.z - p.z_margin:
                continue
            dx = pos[0] - ob.x
            dy = pos[1] - ob.y
            dc = math.hypot(dx, dy)
            if dc < 1e-9:
                ux, uy = 1.0, 0.0
            else:
                ux, uy = dx / dc, dy / dc
            surface = dc - ob.radius
            candidate = (surface, ux, uy, dc)
            if best is None or surface < best[0]:
                best = candidate
        return best

    def _limit_near_pillar(self, vx, vy, pos, obstacles, v_limit):
        """近距柱体的硬安全层（#80）。

        分级净距 = 中心距 - 柱半径 - 机体碰撞半宽：
          - 大于 near_slow_surface：不干预 APF；
          - near_stop_surface..near_slow_surface：线性压低速度上限；
          - 小于等于 near_stop_surface：再删除朝柱心的速度分量，只保留
            低速切向/离开分量，避免停死后无法沿柱面脱困；
          - 中心距 < 0.15 m：直接零水平速度，禁止继续进入柱体投影。
        """
        p = self.p
        nearest = self._nearest_pillar_clearance(pos, obstacles)
        if nearest is None:
            return vx, vy
        surface, ux, uy, center_distance = nearest
        if center_distance < 0.15:
            return 0.0, 0.0

        hull_clearance = max(0.0, surface - p.body_half_width)
        if hull_clearance > p.near_slow_surface:
            return vx, vy

        if hull_clearance <= p.near_stop_surface:
            # u 从柱心指向机体；点积为负表示速度朝柱心。
            inward = vx * ux + vy * uy
            if inward < 0.0:
                vx -= inward * ux
                vy -= inward * uy
            speed_limit = min(p.near_stop_speed, v_limit)
        else:
            span = p.near_slow_surface - p.near_stop_surface
            ratio = ((hull_clearance - p.near_stop_surface) / span
                     if span > 1e-9 else 1.0)
            speed_limit = (p.near_stop_speed
                           + (v_limit - p.near_stop_speed) * ratio)
            speed_limit = min(max(speed_limit, 0.0), v_limit)

        speed = math.hypot(vx, vy)
        if speed > speed_limit:
            if speed_limit <= 1e-9:
                return 0.0, 0.0
            scale = speed_limit / speed
            vx *= scale
            vy *= scale
        return vx, vy

    def _repulsive(self, pos, goal, obstacles, walls):
        p = self.p
        fx = 0.0
        fy = 0.0
        nearest = float("inf")
        dist_ag = math.sqrt((goal[0] - pos[0]) ** 2 + (goal[1] - pos[1]) ** 2
                            + (goal[2] - pos[2]) ** 2)
        tan_gain = p.escape_gain if self._escape_left > 0.0 else 1.0
        rep_scale = p.escape_rep_scale if self._escape_left > 0.0 else 1.0
        z = pos[2]

        # 前进方向单位向量，用于判断障碍在不在前方
        gx = goal[0] - pos[0]
        gy = goal[1] - pos[1]
        g_norm = math.hypot(gx, gy)
        if g_norm > 1e-9:
            gx, gy = gx / g_norm, gy / g_norm
        else:
            gx, gy = 0.0, 0.0

        # 收集 (表面距离, 外法向 ux, uy, 墙体或 None)：z 不重叠的跳过
        contacts = []
        for ob in obstacles:
            if z > ob.z + ob.height + p.z_margin:
                continue
            if z < ob.z - p.z_margin:
                continue
            dx = pos[0] - ob.x
            dy = pos[1] - ob.y
            dc = math.hypot(dx, dy)
            d = dc - ob.radius
            if dc < 1e-9:
                ux, uy = 1.0, 0.0      # 正好在柱心：任选方向推开
            else:
                ux, uy = dx / dc, dy / dc
            d_goal = max(0.0, math.hypot(goal[0] - ob.x, goal[1] - ob.y) - ob.radius)
            contacts.append((d, ux, uy, None, d_goal))

        for wall in walls:
            if z > wall.zmax + p.z_margin or z < wall.zmin - p.z_margin:
                continue
            d, ux, uy = _wall_distance(pos[0], pos[1], wall)
            d_goal = _wall_distance(goal[0], goal[1], wall)[0]
            contacts.append((d, ux, uy, wall, d_goal))

        for (d, ux, uy, wall, d_goal) in contacts:
            if d < nearest:
                nearest = d
            if d >= p.rho0:
                continue
            d_eff = max(d, p.min_surface)
            mag = p.eta * (1.0 / d_eff - 1.0 / p.rho0) / (d_eff * d_eff)
            if mag > p.rep_max:
                mag = p.rep_max
            mag *= rep_scale
            # GNRON：柱子沿用机体-目标距离衰减（保留避障间距）；
            # 墙体按目标-墙表面邻近度衰减（目标近墙时保证可达，破首门穿越 y 伪平衡）。
            if p.rep_goal_decay > 0.0:
                if wall is None:
                    if dist_ag < p.rho0:
                        mag *= (dist_ag / p.rho0) ** p.rep_goal_decay
                elif d_goal < p.rho0:
                    mag *= (d_goal / p.rho0) ** p.rep_goal_decay
            fx += mag * ux
            fy += mag * uy

            # 切向力：只对较近、且位于前进方向上的障碍生效。
            # u 是"障碍指向无人机"，障碍相对无人机的方向是 -u。
            if wall is None:
                if d_eff < p.tan_band and (-ux * gx - uy * gy) > p.tan_align:
                    # 柱子：切向强度与斥力同量级（vortex 思路），贴柱时才推得动
                    w = p.k_tan * tan_gain * mag * (1.0 - d_eff / p.tan_band)
                    tx, ty = self._tangential_direction(ux, uy, gx, gy)
                    fx += w * tx
                    fy += w * ty
            elif _segment_hits_wall(pos[0], pos[1], goal[0], goal[1], wall):
                # 墙体：直线去路被挡才绕行。恒定滑动力（> att_max），
                # 保证滑到墙端而非停在"引力沿墙分量=滑动力"的伪平衡点
                w = p.wall_slide_gain * p.att_max * tan_gain
                tx, ty = self._wall_tangential(pos, wall, ux, uy, goal)
                fx += w * tx
                fy += w * ty

        return fx, fy, nearest

    def _bounds_force(self, pos, bounds):
        """场地边界回复力：距边界小于 margin 时向内推，线性、限幅。"""
        if bounds is None or bounds.margin <= 0.0:
            return 0.0, 0.0
        p = self.p
        fx = 0.0
        fy = 0.0
        m = bounds.margin
        x, y = pos[0], pos[1]
        for dist, ux in ((x - bounds.xmin, 1.0), (bounds.xmax - x, -1.0)):
            if dist < m:
                f = min(p.bounds_gain * (m - max(dist, 0.0)) / m,
                        p.bounds_max)
                fx += f * ux
        for dist, uy in ((y - bounds.ymin, 1.0), (bounds.ymax - y, -1.0)):
            if dist < m:
                f = min(p.bounds_gain * (m - max(dist, 0.0)) / m,
                        p.bounds_max)
                fy += f * uy
        return fx, fy

    # ---------- 内部：切向与卡死逃逸 ----------

    def _tangential_direction(self, ux, uy, gx, gy):
        """切向绕行方向。

        把目标方向投影到垂直于斥力轴的方向，选"更靠近目标"的那一侧。
        柱列/墙体对称时两侧投影互相抵消但都朝前，正好从缝隙穿过去。
        只有目标方向与斥力轴共线（投影退化）时，才退回左法向并用 _sign
        记方向，由卡死逃逸负责翻转。
        """
        g_dot_u = gx * ux + gy * uy
        tx = gx - g_dot_u * ux
        ty = gy - g_dot_u * uy
        norm = math.hypot(tx, ty)
        if norm < 0.1:
            return -uy * self._sign, ux * self._sign
        return tx / norm, ty / norm

    def _wall_tangential(self, pos, wall, ux, uy, goal):
        """墙体切向：沿墙滑向"更近且朝目标"的端头。

        墙是有限长盒体，绕行方向由几何确定（目标在墙哪一侧 / 哪端更近），
        不依赖 _sign，避免逃逸翻转造成两端来回振荡。
        """
        if abs(uy) >= abs(ux):
            # 法向以 y 为主（无人机在墙上/下方）→ 沿 x 滑
            if goal[0] < wall.xmin:
                return -1.0, 0.0
            if goal[0] > wall.xmax:
                return 1.0, 0.0
            near_left = (pos[0] - wall.xmin) < (wall.xmax - pos[0])
            return (-1.0 if near_left else 1.0), 0.0
        # 法向以 x 为主（无人机在墙左/右侧）→ 沿 y 滑
        if goal[1] < wall.ymin:
            return 0.0, -1.0
        if goal[1] > wall.ymax:
            return 0.0, 1.0
        near_low = (pos[1] - wall.ymin) < (wall.ymax - pos[1])
        return 0.0, (-1.0 if near_low else 1.0)

    def _update_escape(self, dist, nearest, dt):
        p = self.p

        if self._escape_left > 0.0:
            self._escape_left -= dt
            if self._escape_left <= 0.0:
                self._escape_left = 0.0
                self._stuck_t = 0.0
                self._stuck_ref = dist
            return

        # 离所有障碍都远（或列表为空）时不需要逃逸，重置窗口
        if nearest > p.rho0:
            self._stuck_t = 0.0
            self._stuck_ref = dist
            return

        if self._stuck_ref is None:
            self._stuck_ref = dist
            self._stuck_t = 0.0
            return

        self._stuck_t += dt
        if self._stuck_t < p.stuck_time:
            return

        # 一个窗口结束：前进量不足就判定卡死，翻转切向并短暂加强
        if (self._stuck_ref - dist) < p.stuck_eps:
            self._escape_left = p.escape_time
            self._sign = -self._sign
            self._escape_count += 1

        self._stuck_t = 0.0
        self._stuck_ref = dist

    @property
    def escape_count(self):
        return self._escape_count
