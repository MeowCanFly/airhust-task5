#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
from collections import deque

# catkin_install_python relay scripts do not reliably put the source directory
# on sys.path. Keep detector imports valid in both devel and install spaces.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from mission_msgs.msg import PassageTarget, PassageTargetArray, RecognitionResult, RecognitionResultArray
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
        self.passage_detector = None
        self.passage_pub = None
        self.passage_history = {}
        self.passage_poses = deque(maxlen=100)

        self.allowed_qr_text = set(rospy.get_param(
            "~qr_text", ["doubao", "qianwen", "pangu"],
        ))
        self.camera_translation = rospy.get_param("~camera_translation", [0.0, 0.0, -0.1])
        self.camera_rpy = rospy.get_param("~camera_rpy", [0.0, 1.5708, 0.0])
        self.ground_z = float(rospy.get_param("~ground_z", 0.0))
        self.image_timeout = float(rospy.get_param("~image_timeout", 0.5))
        self.pose_timeout = float(rospy.get_param("~pose_timeout", 0.5))
        if rospy.get_param("~passage_enabled", False):
            from detectors.passage import PassageDetector

            self.passage_detector = PassageDetector(
                map_offset=rospy.get_param("~passage_map_offset", [9.5, 4.0, 0.0]),
                gate_center_height=float(rospy.get_param("~gate_center_height", 1.0)),
            )
            self.passage_pose_skew = float(rospy.get_param("~passage_pose_skew", 0.1))
            self.passage_pub = rospy.Publisher(
                rospy.get_param("~passage_topic", "/vision/passage_targets"),
                PassageTargetArray, queue_size=1,
            )
        self.pad_detector = None
        self.pad_track_filter = None
        pad_enabled = bool(rospy.get_param("~pad_enabled", False))
        if pad_enabled:
            from detectors.pad import PadDetector, PadTrackFilter

            self.pad_detector = PadDetector(
                model_path=rospy.get_param("~pad_model_path", ""),
                confidence=float(rospy.get_param("~pad_confidence", 0.5)),
                device=rospy.get_param("~pad_device", "cpu"),
                imgsz=int(rospy.get_param("~pad_imgsz", 640)),
            )
            # Initialize the inference backend before the 5 Hz timer can run.
            try:
                self.pad_detector.warmup()
            except Exception as error:
                # Keep gate and QR processing available if warm-up fails.
                rospy.logwarn("PAD warm-up failed: %s", error)
            self.pad_track_filter = PadTrackFilter(
                max_age=float(rospy.get_param("~pad_track_age", 1.3)),
                max_extended_frames=int(rospy.get_param("~pad_track_max_frames", 8)),
                min_confidence=float(rospy.get_param("~pad_track_min_confidence", 0.80)),
                max_center_jump=float(rospy.get_param("~pad_track_max_center_jump", 0.35)),
                min_iou=float(rospy.get_param("~pad_track_min_iou", 0.20)),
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
        if self.passage_detector is not None and msg.header.frame_id == "map":
            self.passage_poses.append(msg)

    def publish_passages(self, now, frame=None, image_stamp=None, camera_info=None):
        if self.passage_pub is None:
            return
        output = PassageTargetArray()
        output.header.frame_id = "map"
        output.header.stamp = now
        current = {}
        if frame is not None:
            # Copy the bounded queue because subscriber callbacks can append concurrently.
            poses = self.passage_poses.copy()
            pose_msg = min(poses, key=lambda msg: abs((msg.header.stamp - image_stamp).to_sec()),
                           default=None)
            if (pose_msg is not None
                    and abs((pose_msg.header.stamp - image_stamp).to_sec()) <= self.passage_pose_skew
                    and self.is_fresh(pose_msg.header.stamp, now, self.pose_timeout)):
                pose = pose_msg.pose
                try:
                    detections = self.passage_detector.detect(
                        frame, camera_info.K,
                        [pose.position.x, pose.position.y, pose.position.z],
                        [pose.orientation.x, pose.orientation.y, pose.orientation.z,
                         pose.orientation.w],
                        self.camera_translation, self.camera_rpy,
                        image_stamp=image_stamp.to_sec(),
                    )
                    current = {(d.kind, d.index): d for d in detections}
                except (cv2.error, TypeError, ValueError) as error:
                    rospy.logwarn_throttle(5.0, "Passage detection failed: %s", error)

        self.passage_history.update(current)
        for key, detection in sorted(self.passage_history.items()):
            target = PassageTarget(kind=detection.kind, index=detection.index)
            target.pose.position.x, target.pose.position.y, target.pose.position.z = detection.center
            target.pose.orientation.w = 1.0
            target.visible = key in current
            target.confidence = detection.confidence if target.visible else 0.0
            output.targets.append(target)
        self.passage_pub.publish(output)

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
        camera_info = self.camera_info
        pose_msg = self.latest_pose
        if image_msg is None:
            self.publish_passages(now)
            self.result_pub.publish(self.empty_result(now))
            return

        output = self.empty_result(image_msg.header.stamp)
        if not self.is_fresh(image_msg.header.stamp, now, self.image_timeout):
            self.publish_passages(now)
            self.result_pub.publish(output)
            return
        if camera_info is None or pose_msg is None:
            self.publish_passages(now)
            rospy.logwarn_throttle(5.0, "Vision detection is waiting for CameraInfo and MAVROS pose")
            self.result_pub.publish(output)
            return
        if not self.is_fresh(pose_msg.header.stamp, now, self.pose_timeout):
            self.publish_passages(now)
            rospy.logwarn_throttle(5.0, "Vision detection is ignoring a stale MAVROS pose")
            self.result_pub.publish(output)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
        except (CvBridgeError, cv2.error, TypeError, ValueError) as error:
            rospy.logwarn_throttle(5.0, "Vision image conversion failed: %s", error)
            self.publish_passages(now)
            self.result_pub.publish(output)
            return

        self.publish_passages(now, frame, image_msg.header.stamp, camera_info)
        try:
            candidates = []
            qr_centers = []
            for detection in self.qr_detector.detect(frame):
                center = detection.center
                qr_centers.append(center)
                text = detection.text.strip()
                if text not in self.allowed_qr_text:
                    rospy.logwarn_throttle(5.0, "Ignoring unexpected QR content: %s", text)
                    continue
                candidates.append(("qr:" + text, 1.0, center, None))

            pose = pose_msg.pose
            drone_position = [pose.position.x, pose.position.y, pose.position.z]
            drone_quaternion = [
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ]
            if self.pad_detector is not None:
                for detection in self.pad_detector.detect(frame):
                    # The PAD model can classify a QR sign as a logo.
                    if any(detection.contains(center) for center in qr_centers):
                        continue
                    point = pixel_to_map(
                        detection.center,
                        camera_info.K,
                        drone_position,
                        drone_quaternion,
                        self.camera_translation,
                        self.camera_rpy,
                        self.ground_z,
                    )
                    if point is None or not self.pad_track_filter.accept(
                            detection, frame.shape, image_msg.header.stamp.to_sec(), point):
                        continue
                    candidates.append((
                        "pad:" + detection.label,
                        detection.confidence,
                        detection.center,
                        point,
                    ))

            results = {}
            for label, confidence, center, point in candidates:
                if point is None:
                    point = pixel_to_map(
                        center,
                        camera_info.K,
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
        except (cv2.error, RuntimeError, TypeError, ValueError) as error:
            rospy.logwarn_throttle(5.0, "Vision processing failed: %s", error)
            output.results = []

        self.result_pub.publish(output)


def main():
    rospy.init_node("perception_vision")
    VisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
