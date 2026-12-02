import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent / "scripts"))

from detectors.passage import PassageDetection, PassageDetector, visible_mean
from qr_geometry import OPTICAL_TO_CAMERA, rpy_to_matrix


class PassageDetectorTest(unittest.TestCase):
    def test_partial_template_requires_enough_visible_samples(self):
        distances = np.array([[1.0, 4.0, np.inf], [1.0, np.inf, np.inf], [np.inf] * 3])
        np.testing.assert_allclose(visible_mean(distances > 3, distances, 2), [0.5, 0.0, 0.0])

    def test_side_gate_silhouette_requires_wall_on_correct_side(self):
        detector = PassageDetector()
        centers = np.array([[11.5, y, 1.0] for y in (3.5, 2.5, 1.5)])
        for opening, wall_y in ((0, 3.0), (2, 2.0)):
            with self.subTest(opening=opening):
                camera = np.tile([11.5, centers[opening, 1], 1.2], (3, 1))

                def sample(points):
                    return np.where(np.isclose(points[..., 1], wall_y), 0.0, 100.0)

                scores = detector._side_gate_scores(centers, camera, sample)
                expected = np.zeros(3)
                expected[opening] = 1.0
                np.testing.assert_allclose(scores, expected)

    def test_center_gate_on_sitl_approach_with_live_pose(self):
        frame = cv2.imread(str(TEST_DIR / "data/passage_gate2_sitl.png"))
        detections = PassageDetector().detect(
            frame,
            [385.360084, 0.0, 320.5, 0.0, 385.360084, 240.5, 0.0, 0.0, 1.0],
            [10.68, 2.50, 2.10],
            [0.0063, -0.0122, 0.0, -0.9999],
            [0.0, 0.0, -0.1],
            [0.0, 1.5708, 0.0],
        )
        self.assertEqual([("gate", 2)], [(d.kind, d.index) for d in detections])
        x, y, z = detections[0].center
        self.assertAlmostEqual(x, 11.5, delta=0.10)
        self.assertAlmostEqual(y, 2.5)
        self.assertAlmostEqual(z, 1.0)

    def test_middle_gate_uses_distinct_approach_images_and_current_corners(self):
        detector = PassageDetector()
        matrix = np.array([[385.36, 0.0, 320.5], [0.0, 385.36, 240.5], [0.0, 0.0, 1.0]])
        rotation = rpy_to_matrix([0.0, np.pi / 2, 0.0]) @ OPTICAL_TO_CAMERA
        position = np.array([11.35, 2.52, 1.20])
        approach = np.array([10.65, 2.52, 2.00])
        gate = PassageDetection("gate", 2, (11.48, 2.5, 1.0), 0.75)

        # Draw opposite wall ends with both physical corners inside the image.
        gray = np.full((480, 640), 255, dtype=np.uint8)
        for sign, border in ((1, 0), (-1, 639)):
            points = np.array([[11.4, 2.5 + sign * 0.5, 0.0], [11.6, 2.5 + sign * 0.5, 0.0]])
            projected = (points - position) @ rotation @ matrix.T
            corners = np.rint(projected[:, :2] / projected[:, 2:]).astype(np.int32)
            outer = [(border, corners[1, 1]), (border, corners[0, 1] - 38)]
            cv2.fillConvexPoly(gray, np.vstack([corners, outer]).astype(np.int32), 95)

        def detect(current, stamp, image=gray, camera=position):
            return detector._detect_second_gate_nearby(current, stamp, image, matrix, camera, rotation, None)

        detect(gate, 1.0, camera=approach)
        detect(gate, 1.0, camera=approach)
        self.assertIsNone(detect(None, 2.0))
        detect(gate, 3.0, camera=approach)
        found = detect(None, 11.0)
        self.assertIsNotNone(found)
        np.testing.assert_allclose(found.center, [11.5, 2.5, 1.0], atol=0.01)
        self.assertGreaterEqual(found.confidence, 0.52)

        black = np.zeros_like(gray)
        half = gray.copy()
        half[:, :320] = 0
        self.assertIsNone(detect(None, 11.2, black))
        self.assertIsNone(detect(None, 11.4, half))
        self.assertIsNone(detect(None, 14.0))
        self.assertIsNone(detect(None, 0.0))
        self.assertIsNone(detect(None, 11.0))
