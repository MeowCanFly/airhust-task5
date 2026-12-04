#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""YOLO pad detection with an injectable model for offline tests."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class PadDetection:
    label: str
    confidence: float
    xyxy: np.ndarray

    @property
    def center(self):
        return np.array([
            (self.xyxy[0] + self.xyxy[2]) / 2.0,
            (self.xyxy[1] + self.xyxy[3]) / 2.0,
        ])

    def has_projectable_center(self, frame_shape):
        # A box clipped by the camera boundary gives a biased ground position.
        height, width = frame_shape[:2]
        left, top, right, bottom = self.xyxy
        return 1.0 < left < right < width - 1.0 and 1.0 < top < bottom < height - 1.0

    def contains(self, pixel):
        left, top, right, bottom = self.xyxy
        x, y = pixel
        return left <= x <= right and top <= y <= bottom


class PadDetector:
    ALLOWED_LABELS = {"doubao", "pangu", "qianwen"}

    def __init__(self, model_path, confidence=0.5, device="cpu", imgsz=640, model=None):
        if not model_path and model is None:
            raise ValueError("pad_model_path is required when pad detection is enabled")
        self.model_path = str(model_path)
        self.confidence = float(confidence)
        self.device = device
        self.imgsz = int(imgsz)
        if model is None:
            if not Path(model_path).is_file():
                raise FileNotFoundError(f"YOLO ONNX model not found: {model_path}")
            try:
                from ultralytics import YOLO
            except ImportError as error:
                raise RuntimeError(
                    "Install YOLO dependencies with "
                    "python3 -m pip install -r src/perception_vision/requirements-yolo.txt"
                ) from error
            model = YOLO(self.model_path, task="detect")
        self.model = model

    def warmup(self):
        frame = np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8)
        self.detect(frame)

    def detect(self, frame):
        results = self.model.predict(
            source=frame,
            device=self.device,
            imgsz=self.imgsz,
            conf=self.confidence,
            verbose=False,
        )
        detections = []
        for result in results:
            for box in result.boxes:
                label = result.names[int(box.cls)]
                if label not in self.ALLOWED_LABELS:
                    continue
                detections.append(PadDetection(
                    label=label,
                    confidence=float(box.conf),
                    xyxy=np.asarray(box.xyxy[0].tolist(), dtype=np.float32),
                ))
        return detections
