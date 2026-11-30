#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from detectors.qr import QRDetector, decode_qr_opencv


class QRDetectorTest(unittest.TestCase):
    def test_decodes_all_mission_labels(self):
        detector = QRDetector()
        for label in ("doubao", "qianwen", "pangu"):
            with self.subTest(label=label):
                image_path = PACKAGE_DIR / "test" / "data" / (label + ".png")
                image = cv2.imread(str(image_path))
                self.assertIsNotNone(image)
                detections = detector.detect(image)
                self.assertEqual([label], [item.text for item in detections])
                self.assertEqual((4, 2), detections[0].points.shape)

    def test_single_only_opencv_fallback(self):
        class SingleOnlyDetector:
            def detectAndDecode(self, gray):
                points = np.array([[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]])
                return "doubao", points, None

        image = cv2.imread(str(PACKAGE_DIR / "test" / "data" / "doubao.png"))
        detections = decode_qr_opencv(image, SingleOnlyDetector())
        self.assertEqual(["doubao"], [item.text for item in detections])


if __name__ == "__main__":
    unittest.main()
