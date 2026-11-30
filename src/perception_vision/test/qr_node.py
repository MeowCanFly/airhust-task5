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


class QRNodeIntegrationTest(unittest.TestCase):
    def setUp(self):
        rospy.init_node("qr_node_integration_test", anonymous=True)
        self.image_pub = rospy.Publisher("/test/image_raw", Image, queue_size=1)
        self.info_pub = rospy.Publisher("/test/camera_info", CameraInfo, queue_size=1, latch=True)
        self.pose_pub = rospy.Publisher("/test/pose", PoseStamped, queue_size=1)
        self.input_timer = None

        qr = cv2.imread(str(Path(__file__).resolve().parent / "data" / "doubao.png"))
        qr = cv2.resize(qr, (240, 240), interpolation=cv2.INTER_NEAREST)
        self.frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        self.frame[120:360, 200:440] = qr

    def tearDown(self):
        if self.input_timer is not None:
            self.input_timer.shutdown()

    def publish_inputs(self, _event):
        now = rospy.Time.now()
        # This VM combines cv_bridge with OpenCV 5, whose CV_8UC3 constants
        # break cv2_to_imgmsg. Construct the standard ROS Image directly.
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

    def wait_for_result(self, require_result, timeout):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while rospy.Time.now() < deadline:
            try:
                result = rospy.wait_for_message(
                    "/test/recognitions",
                    RecognitionResultArray,
                    timeout=1.0,
                )
            except rospy.ROSException:
                continue
            if bool(result.results) == require_result:
                return result
        self.fail("timed out waiting for QR result, require_result=%s" % require_result)

    def test_qr_result_and_stale_input(self):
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
        self.input_timer = rospy.Timer(rospy.Duration(0.05), self.publish_inputs)

        result = self.wait_for_result(require_result=True, timeout=15.0)
        self.assertEqual(1, len(result.results))
        recognition = result.results[0]
        self.assertEqual("qr:doubao", recognition.label)
        self.assertEqual("map", recognition.header.frame_id)
        self.assertAlmostEqual(13.0, recognition.pose.position.x, delta=0.03)
        self.assertAlmostEqual(0.0, recognition.pose.position.y, delta=0.03)
        self.assertAlmostEqual(0.0, recognition.pose.position.z, delta=1e-6)
        self.assertAlmostEqual(1.0, recognition.pose.orientation.w, delta=1e-6)

        self.input_timer.shutdown()
        self.wait_for_result(require_result=False, timeout=5.0)


if __name__ == "__main__":
    rostest.rosrun("perception_vision", "qr_node_integration", QRNodeIntegrationTest)
