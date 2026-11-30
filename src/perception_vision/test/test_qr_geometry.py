#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import sys
import unittest
from pathlib import Path

import numpy as np

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from qr_geometry import pixel_to_map


CAMERA_MATRIX = [
    [385.360084, 0.0, 320.5],
    [0.0, 385.360084, 240.5],
    [0.0, 0.0, 1.0],
]
CAMERA_TRANSLATION = [0.0, 0.0, -0.1]
CAMERA_RPY = [0.0, math.pi / 2.0, 0.0]


class QRGeometryTest(unittest.TestCase):
    def project(self, pixel, position, quaternion):
        return pixel_to_map(
            pixel,
            CAMERA_MATRIX,
            position,
            quaternion,
            CAMERA_TRANSLATION,
            CAMERA_RPY,
        )

    def test_image_center_projects_below_drone(self):
        point = self.project((320.5, 240.5), (13.0, 0.0, 1.2), (0.0, 0.0, 0.0, 1.0))
        np.testing.assert_allclose(point, (13.0, 0.0, 0.0), atol=1e-9)

    def test_image_axes_match_camera_convention(self):
        right = self.project(
            (320.5 + 38.5360084, 240.5),
            (13.0, 0.0, 1.2),
            (0.0, 0.0, 0.0, 1.0),
        )
        down = self.project(
            (320.5, 240.5 + 77.0720168),
            (13.0, 0.0, 1.2),
            (0.0, 0.0, 0.0, 1.0),
        )
        np.testing.assert_allclose(right, (13.0, -0.11, 0.0), atol=1e-9)
        np.testing.assert_allclose(down, (12.78, 0.0, 0.0), atol=1e-9)

    def test_zero_quaternion_is_rejected(self):
        with self.assertRaises(ValueError):
            self.project((320.5, 240.5), (13.0, 0.0, 1.2), (0.0, 0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
