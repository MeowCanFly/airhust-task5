#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS-only input and MAVROS service mock for mission_node.py.

This is a test node. It must never be started together with real MAVROS or
perception publishers, and it is not included in the production bringup.
"""

import threading

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandBoolResponse
from mavros_msgs.srv import CommandTOL, CommandTOLResponse
from mavros_msgs.srv import SetMode, SetModeResponse
from mission_msgs.msg import ObstacleArray, PassageTarget, PassageTargetArray
from mission_msgs.msg import RecognitionResult, RecognitionResultArray
from std_msgs.msg import String


SCENARIOS = ("normal", "empty", "stalled", "invalid")
CATEGORIES = ("doubao", "qianwen", "pangu")
STALLED_INPUTS = ("recognitions", "pose")
INVALID_INPUTS = ("all", "obstacles", "passage", "recognition")
POSE_STEP_M = 0.05


class MockMissionInput(object):
    def __init__(self):
        self.scenario = rospy.get_param("~scenario", "normal")
        self.category = rospy.get_param("~qr_category", "doubao")
        self.stalled_input = rospy.get_param("~stalled_input", "recognitions")
        self.invalid_input = rospy.get_param("~invalid_input", "all")
        self._validate_params()

        self.lock = threading.RLock()
        self.mission_state = "INIT"
        self.goal = (0.0, 0.0, 0.0)
        self.position = (0.0, 0.0, 0.0)
        self.fcu_mode = "MANUAL"
        self.armed = False
        self.landing = False
        self.pose_stall_started = False
        self.recognition_stall_started = False

        self.state_pub = rospy.Publisher("/mavros/state", State, queue_size=10)
        self.pose_pub = rospy.Publisher(
            "/mavros/local_position/pose", PoseStamped, queue_size=10
        )
        self.setpoint_feedback_pub = rospy.Publisher(
            "/mavros/setpoint_raw/target_local", PositionTarget, queue_size=10
        )
        self.recognition_pub = rospy.Publisher(
            "/vision/recognitions", RecognitionResultArray, queue_size=10
        )
        self.passage_pub = rospy.Publisher(
            "/vision/passage_targets", PassageTargetArray, queue_size=10
        )
        self.obstacle_pub = rospy.Publisher(
            "/pointcloud/obstacles", ObstacleArray, queue_size=10
        )

        rospy.Service("/mavros/set_mode", SetMode, self.handle_set_mode)
        rospy.Service("/mavros/cmd/arming", CommandBool, self.handle_arming)
        rospy.Service("/mavros/cmd/land", CommandTOL, self.handle_land)
        rospy.Subscriber("/mission/state", String, self.mission_state_cb, queue_size=10)
        rospy.Subscriber("/mission/goal", PoseStamped, self.goal_cb, queue_size=10)

        self.timers = [
            rospy.Timer(rospy.Duration(0.05), self.publish_flight_inputs),
            rospy.Timer(rospy.Duration(0.10), self.publish_obstacles),
            rospy.Timer(rospy.Duration(0.20), self.publish_vision_inputs),
        ]
        rospy.loginfo(
            "mock_mission_input scenario=%s qr_category=%s stalled_input=%s invalid_input=%s",
            self.scenario, self.category, self.stalled_input, self.invalid_input,
        )

    def _validate_params(self):
        if self.scenario not in SCENARIOS:
            raise ValueError("scenario must be one of %s" % (SCENARIOS,))
        if self.category not in CATEGORIES:
            raise ValueError("qr_category must be one of %s" % (CATEGORIES,))
        if self.stalled_input not in STALLED_INPUTS:
            raise ValueError("stalled_input must be one of %s" % (STALLED_INPUTS,))
        if self.invalid_input not in INVALID_INPUTS:
            raise ValueError("invalid_input must be one of %s" % (INVALID_INPUTS,))

    def mission_state_cb(self, msg):
        with self.lock:
            previous = self.mission_state
            self.mission_state = msg.data
            if self.scenario == "stalled":
                if self.stalled_input == "pose" and msg.data == "TAKEOFF":
                    self.pose_stall_started = True
                if self.stalled_input == "recognitions" and msg.data == "QR_INSPECT":
                    self.recognition_stall_started = True
        if msg.data != previous:
            rospy.loginfo("mock observed mission state: %s", msg.data)
        if msg.data == "DONE":
            rospy.loginfo("mock observed successful mission completion")

    def goal_cb(self, msg):
        if msg.header.frame_id != "map":
            rospy.logwarn("mock ignored goal with frame %s", msg.header.frame_id)
            return
        with self.lock:
            self.goal = (
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
            )

    def handle_set_mode(self, request):
        with self.lock:
            self.fcu_mode = request.custom_mode or "OFFBOARD"
        rospy.loginfo("mock set_mode -> %s", self.fcu_mode)
        return SetModeResponse(mode_sent=True)

    def handle_arming(self, request):
        with self.lock:
            self.armed = bool(request.value)
        rospy.loginfo("mock arming -> %s", self.armed)
        return CommandBoolResponse(success=True)

    def handle_land(self, request):
        del request
        with self.lock:
            self.landing = True
            self.armed = False
        rospy.loginfo("mock land command accepted")
        return CommandTOLResponse(success=True)

    def publish_flight_inputs(self, event):
        del event
        now = rospy.Time.now()
        with self.lock:
            landing = self.landing
            goal = self.goal
            mode = self.fcu_mode
            armed = self.armed
            stop_pose = self.pose_stall_started
            if not stop_pose:
                target = (goal[0], goal[1], 0.0 if landing else goal[2])
                self.position = self.step_toward(self.position, target)
                position = self.position
            else:
                position = self.position

        fcu = State()
        fcu.header.stamp = now
        fcu.connected = True
        fcu.armed = armed
        fcu.mode = mode
        self.state_pub.publish(fcu)

        feedback = PositionTarget()
        feedback.header.stamp = now
        feedback.header.frame_id = "map"
        self.setpoint_feedback_pub.publish(feedback)

        if stop_pose:
            return
        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = "map"
        pose.pose.position.x = position[0]
        pose.pose.position.y = position[1]
        pose.pose.position.z = position[2]
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)

    @staticmethod
    def step_toward(current, target):
        delta = tuple(target[index] - current[index] for index in range(3))
        distance = sum(value * value for value in delta) ** 0.5
        if distance <= POSE_STEP_M:
            return target
        scale = POSE_STEP_M / distance
        return tuple(
            current[index] + delta[index] * scale for index in range(3)
        )

    def publish_obstacles(self, event):
        del event
        msg = ObstacleArray()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.valid = not (
            self.scenario == "invalid"
            and self.invalid_input in ("all", "obstacles")
        )
        msg.obstacles = []
        self.obstacle_pub.publish(msg)

    def publish_vision_inputs(self, event):
        del event
        now = rospy.Time.now()
        with self.lock:
            state = self.mission_state
            stop_recognition = self.recognition_stall_started

        passage = PassageTargetArray()
        passage.header.stamp = now
        passage.header.frame_id = "map"
        if self.scenario != "empty":
            visible = not (
                self.scenario == "invalid"
                and self.invalid_input in ("all", "passage")
            )
            passage.targets = [
                self.make_gate(1, 8.6, -2.5, visible),
                self.make_gate(2, 11.5, -1.5, visible),
            ]
        self.passage_pub.publish(passage)

        if stop_recognition:
            return
        recognition = RecognitionResultArray()
        recognition.header.stamp = now
        recognition.header.frame_id = "map"
        if self.scenario == "invalid" and self.invalid_input in ("all", "recognition"):
            # Keep the fault active during SAFE_HOLD; otherwise a valid empty
            # frame would make the state machine oscillate between hold and QR.
            recognition.results = [
                self.make_recognition("qr:invalid", 13.0, 0.0, now)
            ]
        elif self.scenario == "normal":
            if state == "QR_INSPECT":
                recognition.results = [
                    self.make_recognition("qr:" + self.category, 13.0, 0.0, now)
                ]
            elif state in ("PAD_SEARCH", "PAD_APPROACH", "LAND", "DONE"):
                recognition.results = [
                    self.make_recognition("pad:" + self.category, 15.0, 2.0, now)
                ]
        self.recognition_pub.publish(recognition)

    @staticmethod
    def make_gate(index, x, y, visible):
        target = PassageTarget()
        target.kind = PassageTarget.KIND_GATE
        target.index = index
        target.visible = visible
        target.confidence = 0.95
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = 1.0
        target.pose.orientation.w = 1.0
        return target

    @staticmethod
    def make_recognition(label, x, y, stamp):
        result = RecognitionResult()
        result.header.stamp = stamp
        result.header.frame_id = "map"
        result.label = label
        result.confidence = 0.95
        result.pose.position.x = x
        result.pose.position.y = y
        result.pose.position.z = 0.0
        result.pose.orientation.w = 1.0
        return result


def main():
    rospy.init_node("mock_mission_input")
    MockMissionInput()
    rospy.spin()


if __name__ == "__main__":
    main()
