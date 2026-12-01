#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关任务状态机（集成包）。

状态链：
    INIT -> WAIT_SETPOINT -> TAKEOFF -> HOVER -> OBSTACLE
         -> GATE_APPROACH -> VISION_QR -> PAD -> LAND -> DONE

对外只使用 docs/interfaces.md 登记的 topic：
    发布 /mission/goal (PoseStamped, map)
    发布 /mission/state (String, 1 Hz)
    订阅 /vision/recognition (RecognitionResult)
    订阅 /vision/gate_pose (PoseStamped)
飞行状态与位姿直接订阅 mavros 现有 topic，不新增自定义接口。
"""

import rospy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from mission_msgs.msg import RecognitionResult


INIT = "INIT"
WAIT_SETPOINT = "WAIT_SETPOINT"
TAKEOFF = "TAKEOFF"
HOVER = "HOVER"
OBSTACLE = "OBSTACLE"
GATE_APPROACH = "GATE_APPROACH"
VISION_QR = "VISION_QR"
PAD = "PAD"
LAND = "LAND"
DONE = "DONE"

KNOWN_NAMES = ("doubao", "qianwen", "pangu")
# 仅在视觉没有上报图片位姿时使用的兜底顺序（对应 spawn_random.py 未 shuffle 的情况）
FALLBACK_PAD_Y = {"doubao": -2.0, "qianwen": -4.0, "pangu": -6.0}


class MissionNode(object):
    def __init__(self):
        rospy.init_node("mission_control", anonymous=False)

        # ---------- 参数（全部可在 launch 中覆盖） ----------
        self.hover_z = rospy.get_param("~hover_z", 1.2)
        self.hover_time = rospy.get_param("~hover_time", 3.0)
        self.start_x = rospy.get_param("~start_x", -9.5)
        self.start_y = rospy.get_param("~start_y", -4.0)
        self.obstacle_exit_x = rospy.get_param("~obstacle_exit_x", -2.6)
        self.obstacle_exit_y = rospy.get_param("~obstacle_exit_y", -4.0)
        self.qr_x = rospy.get_param("~qr_x", 3.5)
        self.qr_y = rospy.get_param("~qr_y", -4.0)
        self.pad_x = rospy.get_param("~pad_x", 5.5)
        self.land_z = rospy.get_param("~land_z", 0.12)
        self.pos_tol = rospy.get_param("~pos_tol", 0.4)
        self.z_tol = rospy.get_param("~z_tol", 0.25)
        self.setpoint_warmup = rospy.get_param("~setpoint_warmup", 2.0)
        self.gate_timeout = rospy.get_param("~gate_timeout", 15.0)
        self.skip_mavros = rospy.get_param("~skip_mavros", False)

        # ---------- 发布 / 订阅 ----------
        self.goal_pub = rospy.Publisher(
            "/mission/goal", PoseStamped, queue_size=1, latch=True)
        self.state_pub = rospy.Publisher("/mission/state", String, queue_size=10)

        self.pose = None
        self.mavros_state = State()
        self.qr_answer = None
        self.pad_poses = {}
        self.gate_pose = None

        rospy.Subscriber("/mavros/local_position/pose", PoseStamped,
                         self.pose_cb, queue_size=1)
        rospy.Subscriber("/mavros/state", State,
                         self.mavros_state_cb, queue_size=1)
        rospy.Subscriber("/vision/recognition", RecognitionResult,
                         self.recognition_cb, queue_size=10)
        rospy.Subscriber("/vision/gate_pose", PoseStamped,
                         self.gate_pose_cb, queue_size=1)

        # ---------- mavros 服务（mock 模式下跳过） ----------
        self.set_mode_srv = None
        self.arm_srv = None
        if not self.skip_mavros:
            try:
                rospy.wait_for_service("/mavros/set_mode", timeout=30.0)
                rospy.wait_for_service("/mavros/cmd/arming", timeout=30.0)
                self.set_mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
                self.arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
            except rospy.ROSException as exc:
                rospy.logwarn("mavros 服务不可用，状态机将只发布目标点：%s", exc)
                self.skip_mavros = True
        if self.skip_mavros:
            self.mavros_state.connected = True
            self.mavros_state.armed = True
            self.mavros_state.mode = "OFFBOARD"
            rospy.logwarn("mock 模式：不调用 mavros 的 OFFBOARD / ARM 服务")

        # ---------- 状态 ----------
        self.state = INIT
        self.state_enter_time = rospy.Time.now().to_sec()
        self.last_state_pub_time = 0.0
        self.offboard_done = False
        self.arm_done = False
        self.rate = rospy.Rate(10)

    # ---------------- topic 回调 ----------------
    def pose_cb(self, msg):
        self.pose = msg.pose.position

    def mavros_state_cb(self, msg):
        self.mavros_state = msg

    def recognition_cb(self, msg):
        label = (msg.label or "").strip()
        if ":" not in label:
            return
        kind, name = label.split(":", 1)
        name = name.strip()
        if kind == "qr" and name in KNOWN_NAMES:
            if self.qr_answer != name:
                rospy.loginfo("二维码识别结果：%s (confidence=%.2f)",
                              name, msg.confidence)
            self.qr_answer = name
        elif kind == "pad" and name in KNOWN_NAMES:
            self.pad_poses[name] = (msg.pose.position.x, msg.pose.position.y)

    def gate_pose_cb(self, msg):
        if msg.header.frame_id not in ("", "map", "world"):
            rospy.logwarn_once("/vision/gate_pose 的 frame_id 不是 map：%s",
                               msg.header.frame_id)
        self.gate_pose = msg

    # ---------------- 工具 ----------------
    def transition(self, new_state):
        if new_state == self.state:
            return
        rospy.loginfo("状态切换：%s -> %s", self.state, new_state)
        self.state = new_state
        self.state_enter_time = rospy.Time.now().to_sec()

    def set_goal(self, x, y, z):
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "map"
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = float(z)
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def elapsed(self):
        return rospy.Time.now().to_sec() - self.state_enter_time

    def near(self, x, y, z, xy_tol=None, z_tol=None):
        if self.pose is None:
            return False
        xy_tol = self.pos_tol if xy_tol is None else xy_tol
        z_tol = self.z_tol if z_tol is None else z_tol
        dx = self.pose.x - x
        dy = self.pose.y - y
        dz = self.pose.z - z
        return (dx * dx + dy * dy) <= xy_tol * xy_tol and abs(dz) <= z_tol

    def request_offboard_and_arm(self):
        if self.skip_mavros:
            self.offboard_done = True
            self.arm_done = True
            return
        if self.set_mode_srv is not None and not self.offboard_done:
            try:
                resp = self.set_mode_srv(custom_mode="OFFBOARD")
                self.offboard_done = bool(resp.mode_sent)
                rospy.loginfo("请求 OFFBOARD：%s", self.offboard_done)
            except rospy.ServiceException as exc:
                rospy.logwarn("请求 OFFBOARD 失败：%s", exc)
        if self.arm_srv is not None and self.offboard_done and not self.arm_done:
            try:
                resp = self.arm_srv(True)
                self.arm_done = bool(resp.success)
                rospy.loginfo("请求 ARM：%s", self.arm_done)
            except rospy.ServiceException as exc:
                rospy.logwarn("请求 ARM 失败：%s", exc)

    def target_pad(self):
        if not self.qr_answer:
            return None
        if self.qr_answer in self.pad_poses:
            x, y = self.pad_poses[self.qr_answer]
            return x, y
        rospy.logwarn("未收到 pad:%s 的识别结果，使用兜底 y=%.1f",
                      self.qr_answer, FALLBACK_PAD_Y.get(self.qr_answer, -4.0))
        return self.pad_x, FALLBACK_PAD_Y.get(self.qr_answer, -4.0)

    # ---------------- 状态机 ----------------
    def update(self):
        now = rospy.Time.now().to_sec()

        if self.state == INIT:
            if self.pose is None or not self.mavros_state.connected:
                return
            self.set_goal(self.start_x, self.start_y, self.hover_z)
            if self.elapsed() > 0.5:
                self.transition(WAIT_SETPOINT)

        elif self.state == WAIT_SETPOINT:
            # 先发布目标点，给避障节点时间建立 setpoint 流，再请求 OFFBOARD
            self.set_goal(self.start_x, self.start_y, self.hover_z)
            if self.elapsed() >= self.setpoint_warmup:
                self.request_offboard_and_arm()
                self.transition(TAKEOFF)

        elif self.state == TAKEOFF:
            self.set_goal(self.start_x, self.start_y, self.hover_z)
            # 首次请求失败时持续重试，直到 OFFBOARD / ARM 成功
            if not (self.skip_mavros or
                    (self.offboard_done and self.arm_done)):
                self.request_offboard_and_arm()
            if self.near(self.start_x, self.start_y, self.hover_z) and \
                    (self.skip_mavros or self.mavros_state.armed):
                self.transition(HOVER)

        elif self.state == HOVER:
            self.set_goal(self.start_x, self.start_y, self.hover_z)
            if self.elapsed() >= self.hover_time:
                rospy.loginfo("悬停 %.1f 秒完成，进入避障段", self.hover_time)
                self.transition(OBSTACLE)

        elif self.state == OBSTACLE:
            self.set_goal(self.obstacle_exit_x, self.obstacle_exit_y, self.hover_z)
            if self.near(self.obstacle_exit_x, self.obstacle_exit_y,
                         self.hover_z, xy_tol=0.6):
                rospy.loginfo("到达避障区出口，开始穿门/环")
                self.transition(GATE_APPROACH)

        elif self.state == GATE_APPROACH:
            if self.gate_pose is not None:
                p = self.gate_pose.pose.position
                self.set_goal(p.x, p.y, self.hover_z)
                if self.near(p.x, p.y, self.hover_z, xy_tol=0.5):
                    rospy.loginfo("已穿过门/环中心，前往二维码")
                    self.transition(VISION_QR)
            elif self.elapsed() > self.gate_timeout:
                rospy.logwarn("超时未收到 /vision/gate_pose，使用固定门区航点兜底")
                self.set_goal(2.0, -4.0, self.hover_z)
                if self.near(2.0, -4.0, self.hover_z, xy_tol=0.6):
                    self.transition(VISION_QR)

        elif self.state == VISION_QR:
            self.set_goal(self.qr_x, self.qr_y, self.hover_z)
            if self.near(self.qr_x, self.qr_y, self.hover_z) and self.qr_answer:
                rospy.loginfo("二维码答案：%s，前往对应图片", self.qr_answer)
                self.transition(PAD)

        elif self.state == PAD:
            target = self.target_pad()
            if target is None:
                self.set_goal(self.qr_x, self.qr_y, self.hover_z)
                return
            self.set_goal(target[0], target[1], self.hover_z)
            if self.near(target[0], target[1], self.hover_z):
                self.transition(LAND)

        elif self.state == LAND:
            target = self.target_pad()
            x = target[0] if target else self.pad_x
            y = target[1] if target else self.qr_y
            self.set_goal(x, y, self.land_z)
            if self.pose is not None and self.pose.z <= self.land_z + 0.08:
                self.transition(DONE)

        elif self.state == DONE:
            self.set_goal(self.pad_x, self.qr_y, self.land_z)

        if now - self.last_state_pub_time >= 1.0:
            self.state_pub.publish(String(data=self.state))
            self.last_state_pub_time = now

    def run(self):
        rospy.loginfo("mission_control 已启动，当前状态：%s", self.state)
        while not rospy.is_shutdown():
            try:
                self.update()
            except Exception as exc:  # 状态机不应因单帧异常退出
                rospy.logerr("状态机异常：%s", exc)
            self.rate.sleep()


if __name__ == "__main__":
    MissionNode().run()
