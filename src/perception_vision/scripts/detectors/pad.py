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


@dataclass
class PadTrack:
    anchor_stamp: float
    last_stamp: float
    xyxy: np.ndarray
    map_center: np.ndarray
    extended_frames: int = 0


class PadTrackFilter:
    """Allow a bounded clipped-box extension from a recent full detection."""

    def __init__(self, max_age=1.3, max_extended_frames=8, min_confidence=0.80,
                 max_center_jump=0.35, min_iou=0.20):
        self.max_age = float(max_age)
        self.max_extended_frames = int(max_extended_frames)
        self.min_confidence = float(min_confidence)
        self.max_center_jump = float(max_center_jump)
        self.min_iou = float(min_iou)
        self.tracks = {}
        self.last_stamp = None

    @staticmethod
    def _iou(first, second):
        left = max(first[0], second[0])
        top = max(first[1], second[1])
        right = min(first[2], second[2])
        bottom = min(first[3], second[3])
        intersection = max(0.0, right - left) * max(0.0, bottom - top)
        first_area = max(0.0, first[2] - first[0]) * max(0.0, first[3] - first[1])
        second_area = max(0.0, second[2] - second[0]) * max(0.0, second[3] - second[1])
        union = first_area + second_area - intersection
        return intersection / union if union > 0.0 else 0.0

    def accept(self, detection, frame_shape, image_stamp, map_center):
        stamp = float(image_stamp)
        if self.last_stamp is not None and stamp < self.last_stamp - 1e-6:
            self.tracks.clear()
            self.last_stamp = None
        if self.last_stamp is None or stamp > self.last_stamp:
            self.last_stamp = stamp

        label = detection.label
        track = self.tracks.get(label)
        center = np.asarray(map_center, dtype=float)[:2]
        if detection.has_projectable_center(frame_shape):
            if track is not None and stamp <= track.last_stamp + 1e-6:
                track.xyxy = np.asarray(detection.xyxy, dtype=float).copy()
                return True
            self.tracks[label] = PadTrack(
                anchor_stamp=stamp,
                last_stamp=stamp,
                xyxy=np.asarray(detection.xyxy, dtype=float).copy(),
                map_center=center.copy(),
            )
            return True
        if track is None or stamp <= track.last_stamp + 1e-6:
            return False
        age = stamp - track.anchor_stamp
        if (age > self.max_age
                or track.extended_frames >= self.max_extended_frames
                or detection.confidence < self.min_confidence):
            self.tracks.pop(label, None)
            return False
        if (self._iou(track.xyxy, detection.xyxy) < self.min_iou
                or np.linalg.norm(center - track.map_center) > self.max_center_jump):
            return False
        track.last_stamp = stamp
        track.xyxy = np.asarray(detection.xyxy, dtype=float).copy()
        track.extended_frames += 1
        return True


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
