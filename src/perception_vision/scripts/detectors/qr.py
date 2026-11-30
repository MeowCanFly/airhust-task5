#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""QR decoding with OpenCV."""

from dataclasses import dataclass

import cv2
import numpy as np

try:
    from pyzbar.pyzbar import decode as pyzbar_decode
except (ImportError, OSError):
    pyzbar_decode = None


@dataclass(frozen=True)
class QRDetection:
    text: str
    points: np.ndarray

    @property
    def center(self):
        return self.points.mean(axis=0)


def decode_qr_pyzbar(image):
    detections = []
    if pyzbar_decode is None:
        return detections

    for item in pyzbar_decode(image):
        if item.type != "QRCODE" or len(item.polygon) != 4:
            continue
        try:
            text = item.data.decode("utf-8")
        except UnicodeDecodeError:
            continue
        points = np.array([(point.x, point.y) for point in item.polygon], dtype=np.float32)
        detections.append(QRDetection(text, points))
    return detections


def decode_qr_opencv(image, detector):
    """Decode with OpenCV, supporting versions without the multi-code API."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    detections = []

    if hasattr(detector, "detectAndDecodeMulti"):
        found, texts, points, _ = detector.detectAndDecodeMulti(gray)
        if found and points is not None:
            for text, corners in zip(texts, points):
                if text:
                    detections.append(QRDetection(text, corners.reshape(4, 2)))
            if detections:
                return detections

    text, points, _ = detector.detectAndDecode(gray)
    if text and points is not None:
        detections.append(QRDetection(text, points.reshape(4, 2)))
    return detections


def decode_qr(image, detector):
    """Decode all readable QR codes and retain their four image corners."""
    detections = decode_qr_pyzbar(image)
    return detections if detections else decode_qr_opencv(image, detector)


class QRDetector:
    def __init__(self):
        self._detector = cv2.QRCodeDetector()

    def detect(self, frame):
        return decode_qr(frame, self._detector)
