#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys

# catkin_install_python relay scripts do not reliably put the source directory
# on sys.path. Keep detector imports valid in both devel and install spaces.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from mission_msgs.msg import RecognitionResult, RecognitionResultArray
from sensor_msgs.msg import CameraInfo, Image

from detectors.qr import QRDetector
from qr_geometry import pixel_to_map


class VisionNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.qr_detector = QRDetector()
        self.latest_image = None
        self.camera_info = None
        self.latest_pose = None

        self.allowed_qr_text = set(rospy.get_param(
            "~qr_text", ["doubao", "qianwen", "pangu"],
        ))
        self.camera_translation = rospy.get_param("~camera_translation", [0.0, 0.0, -0.1])
        self.camera_rpy = rospy.get_param("~camera_rpy", [0.0, 1.5708, 0.0])
        self.ground_z = float(rospy.get_param("~ground_z", 0.0))
        self.image_timeout = float(rospy.get_param("~image_timeout", 0.5))
        self.pose_timeout = float(rospy.get_param("~pose_timeout", 0.5))
        self.pad_detector = None
        pad_enabled = bool(rospy.get_param("~pad_enabled", False))
        if pad_enabled:
            from detectors.pad import PadDetector

            self.pad_detector = PadDetector(
                model_path=rospy.get_param("~pad_model_path", ""),
                confidence=float(rospy.get_param("~pad_confidence", 0.5)),
                device=rospy.get_param("~pad_device", "cpu"),
                imgsz=int(rospy.get_param("~pad_imgsz", 640)),
            )
        process_rate = float(rospy.get_param("~process_rate", 5.0))
        if process_rate <= 0:
            raise ValueError("process_rate must be positive")

        result_topic = rospy.get_param("~result_topic", "/vision/recognitions")
        self.result_pub = rospy.Publisher(
            result_topic,
            RecognitionResultArray,
            queue_size=1,
        )
        rospy.Subscriber(
            rospy.get_param("~image_topic", "/usb_cam/image_raw"),
            Image,
            self.image_cb,
            queue_size=1,
            buff_size=2 ** 22,
        )
        rospy.Subscriber(
            rospy.get_param("~camera_info_topic", "/usb_cam/camera_info"),
            CameraInfo,
            self.camera_info_cb,
            queue_size=1,
        )
        rospy.Subscriber(
            rospy.get_param("~pose_topic", "/mavros/local_position/pose"),
            PoseStamped,
            self.pose_cb,
            queue_size=1,
        )
        self.timer = rospy.Timer(rospy.Duration(1.0 / process_rate), self.process)
        rospy.loginfo("Vision node ready, output=%s, pad_enabled=%s", result_topic, pad_enabled)

    def image_cb(self, msg):
        self.latest_image = msg

    def camera_info_cb(self, msg):
        self.camera_info = msg

    def pose_cb(self, msg):
        self.latest_pose = msg

    @staticmethod
    def is_fresh(stamp, now, timeout):
        age = (now - stamp).to_sec()
        return -0.2 <= age <= timeout

    def empty_result(self, stamp):
        output = RecognitionResultArray()
        output.header.frame_id = "map"
        output.header.stamp = stamp
        return output

    def process(self, _event):
        now = rospy.Time.now()
        image_msg = self.latest_image
        if image_msg is None:
            self.result_pub.publish(self.empty_result(now))
            return

        output = self.empty_result(image_msg.header.stamp)
        if not self.is_fresh(image_msg.header.stamp, now, self.image_timeout):
            self.result_pub.publish(output)
            return
        if self.camera_info is None or self.latest_pose is None:
            rospy.logwarn_throttle(5.0, "Vision detection is waiting for CameraInfo and MAVROS pose")
            self.result_pub.publish(output)
            return
        if not self.is_fresh(self.latest_pose.header.stamp, now, self.pose_timeout):
            rospy.logwarn_throttle(5.0, "Vision detection is ignoring a stale MAVROS pose")
            self.result_pub.publish(output)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
            candidates = []
            for detection in self.qr_detector.detect(frame):
                text = detection.text.strip()
                if text not in self.allowed_qr_text:
                    rospy.logwarn_throttle(5.0, "Ignoring unexpected QR content: %s", text)
                    continue
                candidates.append(("qr:" + text, 1.0, detection.center))

            if self.pad_detector is not None:
                for detection in self.pad_detector.detect(frame):
                    candidates.append((
                        "pad:" + detection.label,
                        detection.confidence,
                        detection.center,
                    ))

            pose = self.latest_pose.pose
            drone_position = [pose.position.x, pose.position.y, pose.position.z]
            drone_quaternion = [
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ]
            results = {}
            for label, confidence, center in candidates:
                point = pixel_to_map(
                    center,
                    self.camera_info.K,
                    drone_position,
                    drone_quaternion,
                    self.camera_translation,
                    self.camera_rpy,
                    self.ground_z,
                )
                if point is None:
                    continue

                result = RecognitionResult()
                result.header = output.header
                result.label = label
                result.confidence = confidence
                result.pose.position.x = point[0]
                result.pose.position.y = point[1]
                result.pose.position.z = point[2]
                result.pose.orientation.w = 1.0
                if label not in results or confidence > results[label].confidence:
                    results[label] = result
                rospy.loginfo_throttle(
                    1.0,
                    "%s at map (%.2f, %.2f, %.2f)",
                    label,
                    point[0],
                    point[1],
                    point[2],
                )
            output.results = list(results.values())
        except (CvBridgeError, cv2.error, RuntimeError, TypeError, ValueError) as error:
            rospy.logwarn_throttle(5.0, "Vision processing failed: %s", error)
            output.results = []

        self.result_pub.publish(output)


def main():
    rospy.init_node("perception_vision")
    VisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
