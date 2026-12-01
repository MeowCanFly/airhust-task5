#!/usr/bin/env python3

import unittest
from pathlib import Path

import cv2
import rospy
import rostest
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from mission_msgs.msg import PassageTargetArray
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header


class PassageNodeIntegrationTest(unittest.TestCase):
    def test_current_and_lost_targets(self):
        rospy.init_node("passage_test")
        image_pub = rospy.Publisher("/test/passage/image", Image, queue_size=1)
        info_pub = rospy.Publisher("/test/passage/camera_info", CameraInfo, queue_size=1, latch=True)
        pose_pub = rospy.Publisher("/test/passage/pose", PoseStamped, queue_size=1)
        data = Path(__file__).resolve().parent / "data"
        frame = cv2.imread(str(data / "passage_seed42.png"))
        ring_frame = cv2.imread(str(data / "passage_ring_seed42.png"))
        height, width = frame.shape[:2]
        info = CameraInfo(width=width, height=height,
                          K=[385.360084, 0, 320.5, 0, 385.360084, 240.5, 0, 0, 1])
        info_pub.publish(info)
        empty = self.wait_for_targets(lambda targets: not targets)
        self.assertEqual("map", empty.header.frame_id)

        def publish(image, position):
            stamp = rospy.Time.now()
            pose_pub.publish(PoseStamped(
                header=Header(stamp=stamp, frame_id="map"),
                pose=Pose(position=Point(*position), orientation=Quaternion(w=1)),
            ))
            image_pub.publish(Image(header=Header(stamp=stamp), width=width, height=height,
                                    encoding="bgr8", step=width * 3, data=image.tobytes()))

        timer = rospy.Timer(rospy.Duration(0.1), lambda _: publish(frame, (10.05, 2.5, 6.0)))
        try:
            result = self.wait_for_targets(lambda targets: len(targets) == 2
                                           and all(target.visible for target in targets))
        finally:
            timer.shutdown()

        timer = rospy.Timer(rospy.Duration(0.1), lambda _: publish(ring_frame, (8.5, -1.35, 2.0)))
        try:
            ring = self.wait_for_targets(lambda targets: any(target.kind == "ring" and target.visible
                                                              for target in targets))
        finally:
            timer.shutdown()

        expected = {("gate", 1): (8.611, 1.5, 1.0), ("gate", 2): (11.5, 2.5, 1.0),
                    ("ring", 1): (9.112, -1.077, 1.2)}
        visible = result.targets + [target for target in ring.targets if target.kind == "ring"]
        self.assertEqual(set(expected), {(target.kind, target.index) for target in visible})
        for target in visible:
            point = target.pose.position
            for actual, truth in zip((point.x, point.y, point.z), expected[target.kind, target.index]):
                self.assertAlmostEqual(actual, truth, delta=0.08)
            self.assertEqual(1.0, target.pose.orientation.w)
            self.assertGreater(target.confidence, 0.0)
            self.assertLessEqual(target.confidence, 1.0)

        lost = self.wait_for_targets(lambda targets: len(targets) == 3
                                     and not any(target.visible for target in targets))
        self.assertGreater(lost.header.stamp, ring.header.stamp)
        self.assertEqual(set(expected), {(target.kind, target.index) for target in lost.targets})
        self.assertTrue(all(target.confidence == 0.0 for target in lost.targets))

    def wait_for_targets(self, predicate):
        deadline = rospy.Time.now() + rospy.Duration(6)
        while rospy.Time.now() < deadline:
            msg = rospy.wait_for_message("/vision/passage_targets", PassageTargetArray, timeout=2)
            if predicate(msg.targets):
                return msg
        self.fail("timed out waiting for passage targets")


if __name__ == "__main__":
    rostest.rosrun("perception_vision", "passage_node_integration", PassageNodeIntegrationTest)
