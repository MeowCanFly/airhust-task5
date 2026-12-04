#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import unittest
from pathlib import Path

import cv2
import numpy as np
import rospy
import rostest
from geometry_msgs.msg import PoseStamped
from mission_msgs.msg import RecognitionResultArray
from sensor_msgs.msg import CameraInfo, Image


class PadNodeIntegrationTest(unittest.TestCase):
    def setUp(self):
        rospy.init_node("pad_node_integration_test", anonymous=True)
        self.image_pub = rospy.Publisher("/test/pad_image_raw", Image, queue_size=1)
        self.info_pub = rospy.Publisher("/test/pad_camera_info", CameraInfo, queue_size=1, latch=True)
        self.pose_pub = rospy.Publisher("/test/pad_pose", PoseStamped, queue_size=1)
        self.input_timer = None
        self.frame = np.full((480, 640, 3), 128, dtype=np.uint8)

    def tearDown(self):
        if self.input_timer is not None:
            self.input_timer.shutdown()

    def set_target(self, label):
        if label == "empty":
            self.frame = np.full((480, 640, 3), 128, dtype=np.uint8)
            return
        source = cv2.imread(str(Path(__file__).resolve().parent / "data" / f"pad_{label}.png"))
        source = cv2.resize(source, (240, 240), interpolation=cv2.INTER_NEAREST)
        self.frame = np.full((480, 640, 3), 128, dtype=np.uint8)
        self.frame[120:360, 200:440] = source

    def publish_inputs(self, _event):
        now = rospy.Time.now()
        image = Image()
        image.height = self.frame.shape[0]
        image.width = self.frame.shape[1]
        image.encoding = "bgr8"
        image.step = self.frame.shape[1] * self.frame.shape[2]
        image.data = self.frame.tobytes()
        image.header.stamp = now
        image.header.frame_id = "down::camera_link"
        self.image_pub.publish(image)

        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = "map"
        pose.pose.position.x = 13.0
        pose.pose.position.z = 1.2
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)

    def wait_for_label(self, expected, timeout=20.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < deadline:
            try:
                result = rospy.wait_for_message(
                    "/test/pad_recognitions",
                    RecognitionResultArray,
                    timeout=1.0,
                )
            except rospy.ROSException:
                continue
            if any(item.label == expected for item in result.results):
                return result
        self.fail("timed out waiting for %s" % expected)

    def wait_for_empty(self, timeout=5.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < deadline:
            try:
                result = rospy.wait_for_message(
                    "/test/pad_recognitions",
                    RecognitionResultArray,
                    timeout=1.0,
                )
            except rospy.ROSException:
                continue
            if not result.results:
                return result
        self.fail("timed out waiting for an empty result")

    def test_all_pad_classes_and_empty_background(self):
        info = CameraInfo()
        info.width = 640
        info.height = 480
        info.K = [
            385.360084, 0.0, 320.5,
            0.0, 385.360084, 240.5,
            0.0, 0.0, 1.0,
        ]
        self.info_pub.publish(info)
        rospy.sleep(1.0)

        for label in ("doubao", "pangu", "qianwen"):
            with self.subTest(label=label):
                self.set_target(label)
                self.input_timer = rospy.Timer(rospy.Duration(0.05), self.publish_inputs)
                expected = "pad:" + label
                result = self.wait_for_label(expected)
                self.input_timer.shutdown()
                self.assertEqual([expected], [item.label for item in result.results])
                recognition = result.results[0]
                self.assertGreaterEqual(recognition.confidence, 0.5)
                self.assertAlmostEqual(13.0, recognition.pose.position.x, delta=0.12)
                self.assertAlmostEqual(0.0, recognition.pose.position.y, delta=0.12)
                self.assertAlmostEqual(0.0, recognition.pose.position.z, delta=1e-6)

        qr = cv2.imread(str(Path(__file__).resolve().parent / "data" / "doubao.png"))
        qr = cv2.resize(qr, (200, 200), interpolation=cv2.INTER_NEAREST)
        self.set_target("empty")
        self.frame[140:340, 40:240] = qr
        self.input_timer = rospy.Timer(rospy.Duration(0.05), self.publish_inputs)
        result = self.wait_for_label("qr:doubao")
        self.input_timer.shutdown()
        self.assertEqual(["qr:doubao"], [item.label for item in result.results])

        logo = cv2.imread(str(Path(__file__).resolve().parent / "data" / "pad_doubao.png"))
        logo = cv2.resize(logo, (200, 200), interpolation=cv2.INTER_NEAREST)
        self.frame[140:340, 400:600] = logo
        self.input_timer = rospy.Timer(rospy.Duration(0.05), self.publish_inputs)
        result = self.wait_for_label("pad:doubao")
        self.input_timer.shutdown()
        detections = {item.label: item.pose.position for item in result.results}
        self.assertEqual({"qr:doubao", "pad:doubao"}, set(detections))
        self.assertGreater(abs(detections["qr:doubao"].y - detections["pad:doubao"].y), 0.5)

        self.set_target("empty")
        self.input_timer = rospy.Timer(rospy.Duration(0.05), self.publish_inputs)
        self.wait_for_empty()
        self.input_timer.shutdown()


if __name__ == "__main__":
    rostest.rosrun("perception_vision", "pad_node_integration", PadNodeIntegrationTest)
