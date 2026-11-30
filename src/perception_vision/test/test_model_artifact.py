#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import hashlib
import unittest
from pathlib import Path


MODEL_PATH = Path(__file__).resolve().parents[1] / "models" / "pad-yolo26n.onnx"
EXPECTED_BYTES = 9853987
EXPECTED_SHA256 = "6f157fea7bf0c9d5c90d27db91ce84491b82730f7439c52596531cf4664a70a9"


class ModelArtifactTest(unittest.TestCase):
    def test_model_size_and_sha256(self):
        self.assertTrue(MODEL_PATH.is_file())
        self.assertEqual(EXPECTED_BYTES, MODEL_PATH.stat().st_size)
        digest = hashlib.sha256(MODEL_PATH.read_bytes()).hexdigest()
        self.assertEqual(EXPECTED_SHA256, digest)


if __name__ == "__main__":
    unittest.main()
