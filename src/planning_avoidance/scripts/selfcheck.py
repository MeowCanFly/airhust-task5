#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""避障集成自检（首轮联调用，#11）：真实 ROS 传输下验证契约 §3.1/§5 行为。

只需 roscore + 本包两个节点，**不需要** mavros / Gazebo / 其他方向的包：
    roslaunch planning_avoidance selfcheck.launch

自检自己发布 mock 位姿（30 Hz），因此**不要在真实 mavros 位姿发布时运行**。
逐项验证并打印 PASS/FAIL，全部通过退出码 0，任一失败退出码 1；
结果同时写入日志文件（路径在输出末尾打印）。

场景（对应 #11 要求的三种输入 + 契约安全行为 + #46 中断/恢复）：
  1 valid_obstacles   valid=true + 柱子 → 持续流 ≥20 Hz 且产生侧向绕行
  2 valid_empty       valid=true + 空列表 → 照常飞向目标（契约：不是悬停）
  3 invalid_hover     valid=false → 立即安全悬停
  4 timeout_hover     CROSS_OBSTACLES 停发障碍 >0.5 s → 超时悬停
  5 safe_hold         /mission/state=SAFE_HOLD → 原地保持
  6 low_speed         GATE_CROSS → 水平速度 ≤ ~low_v_max
  7 input_recovery    正常绕行 → valid=false 悬停 → 恢复 valid=true 重新绕行（#46）
  8 near_brake        柱心 0.3 m → 删除朝柱分量且水平速度 ≤ ~near_stop_speed（#80）
"""

import math
import os
import sys
import tempfile

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from std_msgs.msg import String

from mission_msgs.msg import Obstacle, ObstacleArray

SETPOINT_TOPIC = "/mavros/setpoint_raw/local"
POSE_TOPIC = "/mavros/local_position/pose"
OBSTACLES_TOPIC = "/pointcloud/obstacles"
GOAL_TOPIC = "/mission/goal"
STATE_TOPIC = "/mission/state"

MIN_RATE = 18.0          # 契约 ≥20 Hz，留抖动裕量
HOVER_EPS = 0.05         # 悬停速度阈值 m/s
LOW_SPEED_LIMIT = 0.31   # ~low_v_max 默认 0.3 + 裕量


def _speeds(samples):
    return [math.hypot(sp.velocity.x, sp.velocity.y) for _, sp in samples]


def check_stream(samples, duration):
    """持续流且频率达标。"""
    if not samples:
        return False, "无 setpoint 样本"
    rate = len(samples) / max(duration, 1e-6)
    return rate >= MIN_RATE, "rate=%.1f Hz (n=%d)" % (rate, len(samples))


def check_detour(samples):
    """有效柱子：应出现侧向速度（绕行），而不是直直撞向柱子。"""
    ok, detail = check_stream(samples, 3.0)
    if not ok:
        return False, detail
    max_vy = max(abs(sp.velocity.y) for _, sp in samples)
    return max_vy > 0.1, "max|vy|=%.3f m/s, %s" % (max_vy, detail)


def check_flies(samples):
    """有效空列表：照常飞（+x 速度），无谓侧向应为零。"""
    ok, detail = check_stream(samples, 3.0)
    if not ok:
        return False, detail
    vx = sum(sp.velocity.x for _, sp in samples) / len(samples)
    max_vy = max(abs(sp.velocity.y) for _, sp in samples)
    return vx > 0.3 and max_vy < 0.05, "mean_vx=%.3f, max|vy|=%.3f, %s" % (
        vx, max_vy, detail)


def check_hover(samples, warmup=0.3):
    """悬停：warmup 之后所有样本速度近零。"""
    if not samples:
        return False, "无 setpoint 样本（流断了）"
    t0 = samples[0][0]
    late = [(t, sp) for t, sp in samples if t - t0 >= warmup]
    if not late:
        return False, "warmup 后无样本"
    vmax = max(_speeds(late))
    return vmax < HOVER_EPS, "max_speed=%.4f m/s (n=%d)" % (vmax, len(late))


def check_low_speed(samples):
    ok, detail = check_stream(samples, 3.0)
    if not ok:
        return False, detail
    vmax = max(_speeds(samples))
    return vmax <= LOW_SPEED_LIMIT, "max_speed=%.3f m/s, %s" % (vmax, detail)


def check_near_brake(samples):
    """#80：近距柱子必须显著降速，且不得继续朝 +x 柱心前进。"""
    ok, detail = check_stream(samples, 2.0)
    if not ok:
        return False, detail
    vmax = max(_speeds(samples))
    max_vx = max(sp.velocity.x for _, sp in samples)
    return (vmax <= 0.16 and max_vx <= 0.01,
            "max_speed=%.3f, max_vx=%.3f, %s" %
            (vmax, max_vx, detail))


class SelfCheck(object):

    def __init__(self):
        rospy.init_node("avoidance_selfcheck")
        self.pose_xyz = (0.0, 0.0, 1.2)
        self.obs_mode = "empty"
        self.state_name = "INIT"
        self.samples = []
        self.results = []

        rospy.Subscriber(SETPOINT_TOPIC, PositionTarget, self._on_sp,
                         queue_size=500)
        self.pub_pose = rospy.Publisher(POSE_TOPIC, PoseStamped, queue_size=10)
        self.pub_obs = rospy.Publisher(OBSTACLES_TOPIC, ObstacleArray,
                                       queue_size=10)
        self.pub_goal = rospy.Publisher(GOAL_TOPIC, PoseStamped,
                                        queue_size=10, latch=True)
        self.pub_state = rospy.Publisher(STATE_TOPIC, String,
                                         queue_size=10, latch=True)
        rospy.Timer(rospy.Duration(1.0 / 30), self._tick_pose)
        rospy.Timer(rospy.Duration(0.1), self._tick_obs)
        rospy.Timer(rospy.Duration(1.0), self._tick_state)

    # ---- mock 输入 ----
    def _tick_pose(self, _event):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.pose_xyz
        msg.pose.orientation.w = 1.0
        self.pub_pose.publish(msg)

    def _tick_obs(self, _event):
        if self.obs_mode == "stop":
            return
        arr = ObstacleArray()
        arr.header.stamp = rospy.Time.now()
        arr.header.frame_id = "map"
        if self.obs_mode == "normal":
            arr.valid = True
            o = Obstacle()
            o.center.x, o.center.y, o.center.z = 3.0, 0.0, 0.0
            o.radius, o.height = 0.3, 2.0
            arr.obstacles.append(o)
        elif self.obs_mode == "empty":
            arr.valid = True
        elif self.obs_mode == "near":
            arr.valid = True
            o = Obstacle()
            o.center.x, o.center.y, o.center.z = 0.3, 0.0, 0.0
            o.radius, o.height = 0.1, 1.5
            arr.obstacles.append(o)
        else:                      # invalid：故意带假柱子，验证下游必须忽略内容
            arr.valid = False
            o = Obstacle()
            o.center.x, o.center.y, o.center.z = 3.0, 0.0, 0.0
            o.radius, o.height = 0.3, 2.0
            arr.obstacles.append(o)
        self.pub_obs.publish(arr)

    def _tick_state(self, _event):
        self.pub_state.publish(String(data=self.state_name))

    def _on_sp(self, sp):
        self.samples.append((rospy.Time.now().to_sec(), sp))

    def set_goal(self, x, y, z):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0
        self.pub_goal.publish(msg)

    # ---- 场景 ----
    def scenario(self, name, state, obs_mode, pose, goal, duration, check):
        # 先让近邻记忆自然过期，避免上一场景的柱子注入本场景的“正常空列表”。
        self.obs_mode = "empty"
        self.state_name = "CROSS_OBSTACLES"
        self.pub_state.publish(String(data="CROSS_OBSTACLES"))
        rospy.sleep(0.45)
        self.state_name = state
        self.obs_mode = obs_mode
        self.pose_xyz = pose
        self.set_goal(*goal)
        self.pub_state.publish(String(data=state))   # 立即发一次，不等 1 Hz
        rospy.sleep(0.2)                             # 让输入先到位
        self.samples = []
        rospy.sleep(duration)
        ok, detail = check(self.samples)
        self.results.append((name, ok, detail))
        rospy.loginfo("[selfcheck] %s: %s (%s)", name,
                      "PASS" if ok else "FAIL", detail)

    def scenario_input_recovery(self):
        """#46：正常绕行 → valid=false 悬停 → 恢复 valid=true 重新绕行。

        三段各采一段样本分别判定，验证中断后恢复有效输入时导航自动续航。
        绕行段用 3.0 s 窗口（check_detour 按 3.0 s 核算频率）。
        """
        near_pillar = (2.0, 0.0, 1.2)
        goal = (6.0, 0.0, 1.2)
        self.state_name = "CROSS_OBSTACLES"
        self.pose_xyz = near_pillar
        self.set_goal(*goal)
        self.pub_state.publish(String(data="CROSS_OBSTACLES"))

        self.obs_mode = "normal"                 # 段1：正常绕行
        rospy.sleep(0.2)
        self.samples = []
        rospy.sleep(3.0)
        ok1, d1 = check_detour(self.samples)

        self.obs_mode = "invalid"                # 段2：中断→悬停
        rospy.sleep(0.2)
        self.samples = []
        rospy.sleep(2.0)
        ok2, d2 = check_hover(self.samples, warmup=0.3)

        self.obs_mode = "normal"                 # 段3：恢复→重新绕行
        rospy.sleep(0.2)
        self.samples = []
        rospy.sleep(3.0)
        ok3, d3 = check_detour(self.samples)

        ok = ok1 and ok2 and ok3
        detail = "detour[%s] hover[%s] recover[%s]" % (d1, d2, d3)
        self.results.append(("input_recovery", ok, detail))
        rospy.loginfo("[selfcheck] input_recovery: %s (%s)",
                      "PASS" if ok else "FAIL", detail)

    def run(self):
        # 等避障节点出流（它需要先收到位姿）
        rospy.loginfo("[selfcheck] 等待 setpoint 流（最多 10 s）…")
        deadline = rospy.Time.now().to_sec() + 10.0
        while not self.samples and rospy.Time.now().to_sec() < deadline:
            rospy.sleep(0.1)
        if not self.samples:
            self.results.append(("stream_start", False,
                                 "10 s 内无 setpoint：avoidance_node 是否在运行？"))
            return

        near_pillar = (2.0, 0.0, 1.2)   # 距柱面 0.7 m < rho0，斥力/切向生效
        goal = (6.0, 0.0, 1.2)
        self.scenario("valid_obstacles", "CROSS_OBSTACLES", "normal",
                      near_pillar, goal, 3.0, check_detour)
        self.scenario("valid_empty", "CROSS_OBSTACLES", "empty",
                      near_pillar, goal, 3.0, check_flies)
        self.scenario("near_brake", "CROSS_OBSTACLES", "near",
                      (0.0, 0.0, 1.2), goal, 2.0, check_near_brake)
        self.scenario("invalid_hover", "CROSS_OBSTACLES", "invalid",
                      near_pillar, goal, 2.0,
                      lambda s: check_hover(s, warmup=0.3))
        self.scenario("timeout_hover", "CROSS_OBSTACLES", "stop",
                      near_pillar, goal, 1.5,
                      lambda s: check_hover(s, warmup=0.6))
        self.scenario("safe_hold", "SAFE_HOLD", "normal",
                      near_pillar, goal, 2.0,
                      lambda s: check_hover(s, warmup=0.3))
        self.scenario("low_speed", "GATE_CROSS", "empty",
                      (0.0, 0.0, 1.2), goal, 3.0, check_low_speed)
        self.scenario_input_recovery()

    def report(self):
        lines = []
        lines.append("=" * 60)
        lines.append("planning_avoidance 集成自检结果")
        for name, ok, detail in self.results:
            lines.append("  [%s] %-16s %s" % ("PASS" if ok else "FAIL",
                                              name, detail))
        all_ok = bool(self.results) and all(ok for _, ok, _ in self.results)
        lines.append("总计: %d 项, 通过 %d, 失败 %d" % (
            len(self.results), sum(1 for _, ok, _ in self.results if ok),
            sum(1 for _, ok, _ in self.results if not ok)))
        lines.append("结论: %s" % ("ALL PASS" if all_ok else "FAILED"))
        log_path = os.path.join(tempfile.gettempdir(), "avoidance_selfcheck.log")
        try:
            with open(log_path, "w", encoding="utf-8") as f:
                f.write("\n".join(lines) + "\n")
            lines.append("日志: %s" % log_path)
        except OSError as exc:
            lines.append("日志写入失败: %s" % exc)
        text = "\n".join(lines)
        print(text)
        rospy.loginfo("\n%s", text)
        return all_ok


def main():
    sc = SelfCheck()
    sc.run()
    ok = sc.report()
    rospy.signal_shutdown("selfcheck done")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
