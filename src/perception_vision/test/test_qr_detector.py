#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import unittest
from pathlib import Path

import cv2

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from detectors.qr import QRDetector, decode_qr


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
            def __init__(self):
                self.detector = cv2.QRCodeDetector()

            def detectAndDecode(self, gray):
                return self.detector.detectAndDecode(gray)

        image = cv2.imread(str(PACKAGE_DIR / "test" / "data" / "doubao.png"))
        detections = decode_qr(image, SingleOnlyDetector())
        self.assertEqual(["doubao"], [item.text for item in detections])


if __name__ == "__main__":
    unittest.main()
