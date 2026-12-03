"""Fit a clipped middle-gate opening from both wall ends in the current image."""

import cv2
import numpy as np


_GROUND_CORNERS = np.array([[[-0.1, 0.5], [0.1, 0.5]],
                            [[-0.1, -0.5], [0.1, -0.5]]])


def _wall_endpoints(gray):
    """Find the two inner vertices of each wall contour at the image borders."""
    height, width = gray.shape
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    ends = []
    for left in (True, False):
        candidates = []
        for contour in contours:
            x, _, span, _ = cv2.boundingRect(contour)
            area = cv2.contourArea(contour) / (width * height)
            if not 0.014 <= area <= 0.42:
                continue
            if left and (x > 2 or not 0.08 * width <= x + span <= 0.42 * width):
                continue
            if not left and (x + span < width - 2 or not 0.58 * width <= x <= 0.92 * width):
                continue
            polygon = cv2.approxPolyDP(contour, 0.004 * width, True).reshape(-1, 2)
            if not 4 <= len(polygon) <= 6:
                continue
            inner = abs(polygon[:, 0] - width / 2)
            end = polygon[inner <= inner.min() + width * 0.035]
            if len(end) != 2 or not 0.042 * height <= abs(end[1, 1] - end[0, 1]) <= 0.31 * height:
                continue
            outer = polygon[:, 0] if left else width - 1 - polygon[:, 0]
            if np.count_nonzero(outer < width * 0.025) >= 2:
                candidates.append(end)
        if len(candidates) != 1:
            return None
        ends.append(candidates[0])
    return np.asarray(ends, dtype=float)


def fit_middle_gate(gray, intrinsics, camera_position, map_from_optical, ground_z):
    """Return the center XY and confidence when all four ground corners agree."""
    ends = _wall_endpoints(gray)
    if ends is None:
        return None
    pixels = np.column_stack((ends.reshape(4, 2), np.ones(4)))
    try:
        rays = np.linalg.solve(intrinsics, pixels.T).T @ map_from_optical.T
    except np.linalg.LinAlgError:
        return None
    if np.any(rays[:, 2] >= -0.1):
        return None

    # Intersect the rays with a plane one meter below the camera. The known
    # opening width and wall thickness jointly fit the camera's height above it.
    unit_ground = (rays[:, :2] / -rays[:, 2:]).reshape(2, 2, 2)
    unit_ground = np.array([pair[np.argsort(pair[:, 0])] for pair in unit_ground])
    unit_ground_center = unit_ground.mean(axis=(0, 1))
    centered = unit_ground - unit_ground_center
    height = float((centered * _GROUND_CORNERS).sum() / np.square(centered).sum())
    error = np.linalg.norm(centered * height - _GROUND_CORNERS, axis=-1).max()
    if (height <= 0 or abs(height - (camera_position[2] - ground_z)) > 0.27
            or error >= 0.055):
        return None
    center = camera_position[:2] + unit_ground_center * height
    return center, float(1.0 - error / 0.115)
