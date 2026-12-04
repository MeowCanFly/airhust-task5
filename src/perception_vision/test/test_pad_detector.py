#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import unittest
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from detectors.pad import PadDetection, PadDetector


class FakeBox:
    def __init__(self, cls, conf, xyxy):
        self.cls = cls
        self.conf = conf
        self.xyxy = [np.asarray(xyxy)]


class FakeResult:
    def __init__(self):
        self.names = {0: "doubao", 1: "pangu", 2: "qianwen", 3: "other"}
        self.boxes = [
            FakeBox(0, 0.91, [10, 20, 110, 120]),
            FakeBox(1, 0.82, [200, 40, 300, 180]),
            FakeBox(3, 0.99, [0, 0, 50, 50]),
        ]


class FakeModel:
    def __init__(self):
        self.options = None

    def predict(self, **options):
        self.options = options
        return [FakeResult()]


class PadDetectorTest(unittest.TestCase):
    def test_requires_unclipped_bounds_for_projection(self):
        shape = (480, 640, 3)
        visible = PadDetection("doubao", 0.95, np.array([20, 20, 200, 200]))
        self.assertTrue(visible.has_projectable_center(shape))
        self.assertTrue(visible.contains((50, 50)))
        self.assertFalse(visible.contains((250, 50)))
        for bounds in ([0.5, 20, 200, 200], [20, 0, 200, 200],
                       [20, 20, 639.9, 200], [20, 20, 200, 479.9]):
            with self.subTest(bounds=bounds):
                cropped = PadDetection("doubao", 0.95, np.array(bounds))
                self.assertFalse(cropped.has_projectable_center(shape))

    def test_filters_labels_and_returns_box_centers(self):
        model = FakeModel()
        detector = PadDetector("unused.onnx", confidence=0.6, model=model)
        detections = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))

        self.assertEqual(["doubao", "pangu"], [item.label for item in detections])
        np.testing.assert_allclose(detections[0].center, [60, 70])
        np.testing.assert_allclose(detections[1].center, [250, 110])
        self.assertEqual(0.6, model.options["conf"])
        self.assertEqual("cpu", model.options["device"])
        self.assertFalse(model.options["verbose"])


if __name__ == "__main__":
    unittest.main()
