#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS adapter for the mission state machine."""

import os
import sys
import threading
from dataclasses import fields

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from mission_msgs.msg import ObstacleArray, PassageTargetArray, RecognitionResultArray
from std_msgs.msg import String

from mission_state_machine import (
    FlightStateSample,
    MissionConfig,
    MissionStateMachine,
    ObstacleBatch,
    PassageBatch,
    PassageItem,
    PoseSample,
    RecognitionBatch,
    RecognitionItem,
    SetpointSample,
)


class MissionNode(object):
    def __init__(self):
        defaults = MissionConfig()
        values = {
            item.name: rospy.get_param("~" + item.name, getattr(defaults, item.name))
            for item in fields(MissionConfig)
        }
        self.machine = MissionStateMachine(MissionConfig(**values))
        self.lock = threading.RLock()
        self.update_rate = float(rospy.get_param("~update_rate_hz", 20.0))
        if self.update_rate <= 0:
            raise ValueError("update_rate_hz must be positive")
        # The map spawner starts in parallel, so the layout parameters may not
        # exist yet at init time. Poll gently until they show up; until then
        # the state machine keeps the fixed fallback observation point.
        self.layout_gate1_loaded = False
        self.last_layout_check = None
        self.layout_run_id = ""

        # These are the only two publishers in the production mission node.
        self.goal_pub = rospy.Publisher(
            "/mission/goal", PoseStamped, queue_size=1, latch=True
        )
        self.state_pub = rospy.Publisher(
            "/mission/state", String, queue_size=1, latch=True
        )

        self.set_mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arming_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.land_srv = rospy.ServiceProxy("/mavros/cmd/land", CommandTOL)

        rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self.pose_cb, queue_size=10
        )
        rospy.Subscriber("/mavros/state", State, self.fcu_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/setpoint_raw/target_local",
            PositionTarget,
            self.setpoint_cb,
            queue_size=20,
        )
        rospy.Subscriber(
            "/pointcloud/obstacles", ObstacleArray, self.obstacles_cb, queue_size=10
        )
        rospy.Subscriber(
            "/vision/passage_targets",
            PassageTargetArray,
            self.passage_cb,
            queue_size=10,
        )
        rospy.Subscriber(
            "/vision/recognitions",
            RecognitionResultArray,
            self.recognition_cb,
            queue_size=10,
        )

    @staticmethod
    def now():
        return rospy.Time.now().to_sec()

    def try_load_layout_gate1(self, now):
        """Adopt the atomic /mission_layout/gate1 (map) once the spawner sets it.

        Registered map parameter only; never Gazebo ground truth. The value
        is validated as one complete layout version (frame, finiteness,
        bounds, legal lane); a missing parameter keeps polling, an invalid
        one is rejected once and the calibrated fixed observation point is
        kept — defaults are never mixed with a partial layout (issue #11
        vision review 2026-12-05, conditions 2/4). The layout is adopted
        once and never re-read afterwards, so no hot update can move the
        observation point mid-flight (condition 4).
        """
        if self.layout_gate1_loaded:
            return
        if self.last_layout_check is not None and now - self.last_layout_check < 1.0:
            return
        self.last_layout_check = now
        try:
            value = rospy.get_param("/mission_layout/gate1", None)
        except (rospy.ROSException, rospy.ROSInitException):
            return
        if value is None:
            return
        if not self.layout_run_id:
            try:
                self.layout_run_id = str(rospy.get_param("/run_id", ""))
            except (rospy.ROSException, rospy.ROSInitException):
                return
        if not self.layout_run_id:
            rospy.logwarn_throttle(
                5.0,
                "Cannot validate /mission_layout/gate1 without /run_id; "
                "keeping the fixed fallback while waiting",
            )
            return
        status, parsed = self.machine.layout_gate1_status(
            value, self.layout_run_id
        )
        if status == "wait":
            # A reused ROS master can briefly expose the previous launch's
            # payload before mission_spawner clears it. This is not an invalid
            # current-run layout, so keep polling instead of locking fallback.
            return
        if status == "invalid":
            self.layout_gate1_loaded = True
            rospy.logwarn(
                "Invalid /mission_layout/gate1=%s; keeping fixed fallback "
                "observation point",
                value,
            )
            return
        if status != "ready" or parsed is None:
            rospy.logerr_throttle(
                5.0,
                "Unexpected /mission_layout/gate1 validation status: %s",
                status,
            )
            return
        x, y = parsed
        with self.lock:
            accepted = self.machine.set_layout_gate1(x, y)
        if accepted:
            self.layout_gate1_loaded = True
            rospy.loginfo(
                "First-gate layout loaded: run_id=%s gate1=(%.3f, %.3f) map, "
                "observe_x = gate1_x - %.2f",
                self.layout_run_id or "<none>",
                x,
                y,
                self.machine.config.gate1_observe_offset_x,
            )

    def pose_cb(self, msg):
        sample = PoseSample(
            stamp=msg.header.stamp.to_sec(),
            received=self.now(),
            frame_id=msg.header.frame_id,
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            z=msg.pose.position.z,
        )
        with self.lock:
            self.machine.add_pose(sample)

    def fcu_cb(self, msg):
        sample = FlightStateSample(
            received=self.now(),
            connected=msg.connected,
            armed=msg.armed,
            mode=msg.mode,
        )
        with self.lock:
            self.machine.add_fcu_state(sample)

    def setpoint_cb(self, msg):
        sample = SetpointSample(
            stamp=msg.header.stamp.to_sec(), received=self.now()
        )
        with self.lock:
            self.machine.add_setpoint(sample)

    def obstacles_cb(self, msg):
        sample = ObstacleBatch(
            stamp=msg.header.stamp.to_sec(),
            received=self.now(),
            frame_id=msg.header.frame_id,
            valid=msg.valid,
        )
        with self.lock:
            self.machine.add_obstacles(sample)

    def passage_cb(self, msg):
        targets = [
            PassageItem(
                kind=target.kind,
                index=target.index,
                visible=target.visible,
                confidence=target.confidence,
                x=target.pose.position.x,
                y=target.pose.position.y,
                z=target.pose.position.z,
                orientation=(
                    target.pose.orientation.x,
                    target.pose.orientation.y,
                    target.pose.orientation.z,
                    target.pose.orientation.w,
                ),
            )
            for target in msg.targets
        ]
        sample = PassageBatch(
            stamp=msg.header.stamp.to_sec(),
            received=self.now(),
            frame_id=msg.header.frame_id,
            targets=targets,
        )
        with self.lock:
            self.machine.add_passage_targets(sample)

    def recognition_cb(self, msg):
        items = [
            RecognitionItem(
                label=item.label,
                stamp=item.header.stamp.to_sec(),
                frame_id=item.header.frame_id,
                confidence=item.confidence,
                x=item.pose.position.x,
                y=item.pose.position.y,
                z=item.pose.position.z,
            )
            for item in msg.results
        ]
        sample = RecognitionBatch(
            stamp=msg.header.stamp.to_sec(),
            received=self.now(),
            frame_id=msg.header.frame_id,
            items=items,
        )
        with self.lock:
            self.machine.add_recognitions(sample)

    def call_service(self, request):
        try:
            if request.name == "set_mode":
                response = self.set_mode_srv(custom_mode=request.value)
                success = bool(response.mode_sent)
            elif request.name == "arming":
                response = self.arming_srv(value=request.value)
                success = bool(response.success)
            elif request.name == "land":
                response = self.land_srv()
                success = bool(response.success)
            else:
                raise ValueError("Unknown service request: %s" % request.name)
        except (rospy.ServiceException, rospy.ROSException) as exc:
            rospy.logerr("MAVROS service %s raised: %s", request.name, exc)
            success = False
        with self.lock:
            self.machine.complete_service(request.name, success)

    def publish_goal(self, goal):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x = goal.x
        msg.pose.position.y = goal.y
        msg.pose.position.z = goal.z
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def emit_logs(self):
        for level, text in self.machine.drain_logs():
            logger = {
                "info": rospy.loginfo,
                "warn": rospy.logwarn,
                "error": rospy.logerr,
                "fatal": rospy.logfatal,
            }[level]
            logger("%s", text)

    def run(self):
        rate = rospy.Rate(self.update_rate)
        published_state_version = -1
        published_goal_version = -1
        last_state_publish = None
        while not rospy.is_shutdown():
            now = self.now()
            self.try_load_layout_gate1(now)
            with self.lock:
                self.machine.update(now)
                state = self.machine.state
                state_version = self.machine.state_version
                goal = self.machine.goal
                goal_version = self.machine.goal_version
                requests = self.machine.drain_services()
                self.emit_logs()

            state_changed = state_version != published_state_version
            state_due = last_state_publish is None or now - last_state_publish >= 1.0
            if state_changed or state_due:
                self.state_pub.publish(String(data=state))
                published_state_version = state_version
                last_state_publish = now
            if goal is not None and goal_version != published_goal_version:
                self.publish_goal(goal)
                published_goal_version = goal_version

            for request in requests:
                self.call_service(request)
            with self.lock:
                self.emit_logs()
            rate.sleep()


def main():
    rospy.init_node("mission_control")
    node = MissionNode()
    node.run()


if __name__ == "__main__":
    main()
