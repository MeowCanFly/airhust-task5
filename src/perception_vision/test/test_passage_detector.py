import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent / "scripts"))

from detectors.passage import PassageDetector, visible_mean


class PassageDetectorTest(unittest.TestCase):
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
