import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent / "scripts"))

from detectors.passage import PassageDetector, visible_mean
from detectors.ring_feet import fit_ring_feet
from qr_geometry import OPTICAL_TO_CAMERA, rpy_to_matrix


class PassageDetectorTest(unittest.TestCase):
    def test_low_ring_requires_two_ground_contacts(self):
        matrix = np.array([[385.36, 0.0, 320.5], [0.0, 385.36, 240.5], [0.0, 0.0, 1.0]])
        rotation = rpy_to_matrix([0.0, np.pi / 2, 0.0]) @ OPTICAL_TO_CAMERA
        bounds = np.array([[8.35, -1.45], [11.15, 0.45]])
        center = np.array([9.0, -0.5])

        for direction in (-1, 1):
            with self.subTest(direction=direction):
                position = np.array([center[0] - direction * 0.58, center[1], 1.15])
                gray = np.full((480, 640), 252, dtype=np.uint8)
                feet = []
                for side in (-1, 1):
                    points = np.array([[center[0] + x, center[1] + side * y, z]
                                       for x in (-0.0525, 0.0525)
                                       for y in (0.5, 0.605) for z in (0.0, 0.4)])
                    projected = (points - position) @ rotation @ matrix.T
                    pixels = np.rint(projected[:, :2] / projected[:, 2:]).astype(np.int32)
                    feet.append(cv2.convexHull(pixels))
                for foot in feet:
                    cv2.fillConvexPoly(gray, foot, 100)
                match = fit_ring_feet(gray, matrix, position, rotation, 0.0, bounds)
                self.assertIsNotNone(match)
                np.testing.assert_allclose(match[0], center, atol=0.04)
                cv2.fillConvexPoly(gray, feet[0], 252)
                self.assertIsNone(fit_ring_feet(gray, matrix, position, rotation, 0.0, bounds))

    def test_partial_template_requires_enough_visible_samples(self):
        distances = np.array([[1.0, 4.0, np.inf], [1.0, np.inf, np.inf], [np.inf] * 3])
        np.testing.assert_allclose(visible_mean(distances > 3, distances, 2), [0.5, 0.0, 0.0])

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
