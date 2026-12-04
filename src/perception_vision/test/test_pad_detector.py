#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import unittest
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from detectors.pad import PadDetection, PadDetector, PadTrackFilter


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

    def test_track_filter_allows_bounded_same_label_edge_extension(self):
        shape = (480, 640, 3)
        tracker = PadTrackFilter()
        full = PadDetection("pangu", 0.97, np.array([35, 91, 398, 448]))
        clipped = PadDetection("pangu", 0.96, np.array([3, 133, 381, 480]))

        self.assertTrue(tracker.accept(full, shape, 10.0, [15.00, -2.00, 0.0]))
        self.assertTrue(tracker.accept(clipped, shape, 10.2, [15.05, -2.01, 0.0]))
        self.assertFalse(tracker.accept(clipped, shape, 10.2, [15.05, -2.01, 0.0]))

    def test_track_filter_rejects_clipping_without_a_recent_full_box(self):
        shape = (480, 640, 3)
        clipped = PadDetection("pangu", 0.96, np.array([3, 133, 381, 480]))
        self.assertFalse(
            PadTrackFilter().accept(clipped, shape, 10.0, [15.0, -2.0, 0.0])
        )

    def test_track_filter_enforces_age_confidence_overlap_and_map_motion(self):
        shape = (480, 640, 3)
        full = PadDetection("pangu", 0.97, np.array([35, 91, 398, 448]))
        clipped = PadDetection("pangu", 0.96, np.array([3, 133, 381, 480]))

        tracker = PadTrackFilter()
        self.assertTrue(tracker.accept(full, shape, 10.0, [15.0, -2.0, 0.0]))
        self.assertFalse(tracker.accept(clipped, shape, 11.31, [15.0, -2.0, 0.0]))

        tracker = PadTrackFilter()
        self.assertTrue(tracker.accept(full, shape, 10.0, [15.0, -2.0, 0.0]))
        low_confidence = PadDetection("pangu", 0.70, clipped.xyxy)
        self.assertFalse(
            tracker.accept(low_confidence, shape, 10.2, [15.0, -2.0, 0.0])
        )

        tracker = PadTrackFilter()
        self.assertTrue(tracker.accept(full, shape, 10.0, [15.0, -2.0, 0.0]))
        self.assertFalse(
            tracker.accept(clipped, shape, 10.2, [15.5, -2.0, 0.0])
        )

        tracker = PadTrackFilter()
        self.assertTrue(tracker.accept(full, shape, 10.0, [15.0, -2.0, 0.0]))
        unrelated = PadDetection("pangu", 0.96, np.array([600, 100, 640, 480]))
        self.assertFalse(
            tracker.accept(unrelated, shape, 10.2, [15.0, -2.0, 0.0])
        )


if __name__ == "__main__":
    unittest.main()
