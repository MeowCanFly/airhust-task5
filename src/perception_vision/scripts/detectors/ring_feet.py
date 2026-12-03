"""Fit the ground contacts of both square-ring legs in the current image."""

import cv2
import numpy as np


# Ground-plane raster at 5 mm per pixel. The inner edges of the legs are 1 m apart.
SCALE = 200
# Leave room for the outside patches when the camera is laterally offset.
HALF_WIDTH = 0.90
RANGE = 1.26
WIDTH = round(2 * HALF_WIDTH * SCALE)
HEIGHT = round(RANGE * SCALE)
SEPARATION = SCALE
LATERAL_TOLERANCE = 23
LONGITUDINAL_TOLERANCE = 5
PAIR_WINDOW = np.ones((2 * LONGITUDINAL_TOLERANCE + 1, 2 * LATERAL_TOLERANCE + 1), np.uint8)
GRID_Y, GRID_X = np.ogrid[:HEIGHT, :WIDTH]


def _ground_view(gray, matrix, position, rotation, ground_z, direction):
    corner = np.array([position[0] + direction * RANGE, position[1] + HALF_WIDTH, ground_z])
    plane = np.array([[0.0, -direction / SCALE, 0.0],
                      [-1.0 / SCALE, 0.0, 0.0],
                      [0.0, 0.0, 0.0]])
    plane[:, 2] = corner - position
    transform = matrix @ rotation.T @ plane
    flags = cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR
    rectified = cv2.warpPerspective(gray, transform, (WIDTH, HEIGHT), flags=flags, borderValue=255)
    # A crop boundary must not supply evidence for a leg or a bright floor.
    border = cv2.warpPerspective(np.zeros_like(gray), transform, (WIDTH, HEIGHT),
                                 flags=flags, borderValue=255)
    depth = transform[2, 0] * GRID_X + transform[2, 1] * GRID_Y + transform[2, 2]
    return rectified.astype(np.float32), ((border < 120) & (depth > 0.1)).astype(np.float32)


def _patch_mean(image, size, dx, dy):
    return np.roll(cv2.blur(image, size), (-dy, -dx), axis=(0, 1))


def _contact_score(image, valid, outward, contact):
    # The score is indexed by the inner corner of the foot at floor level.
    foot = _patch_mean(image, (12, 4), outward * 9, -3)
    floor = _patch_mean(image, (13, 4), outward * 9, 4)
    inside_gap = _patch_mean(image, (11, 4), -outward * 8, -3)
    outside_leg = _patch_mean(image, (8, 4), outward * 24, -3)
    above = _patch_mean(image, (10, 4), outward * 9, -7)
    outside_floor = _patch_mean(image, (8, 4), outward * 24, 4)
    contact_contrast = floor - foot
    outside_contrast = (outside_leg - foot) * 1.15
    # At a floor color boundary, the outside patch can be dim in both rows.
    # Require the contact to be stronger than the change in that outside patch.
    dim_background = (floor - outside_floor >= 25) & (outside_leg - foot >= 12)
    local_contrast = contact_contrast - np.abs(outside_floor - outside_leg)
    outside_contrast = np.maximum(outside_contrast, np.where(dim_background, local_contrast, 0.0))
    contrast = np.minimum.reduce((contact_contrast, inside_gap - foot,
                                  outside_contrast, (floor - above) * 1.3))
    in_frame = ((_patch_mean(valid, (30, 15), outward * 2, -1) > 0.995)
                & (_patch_mean(valid, (8, 11), outward * 24, 0) > 0.995))
    edge_support = _patch_mean(contact, (13, 1), outward * 10, 0) >= 0.76
    score = np.where(in_frame & edge_support, np.clip((contrast - 20) / 105, 0, 1), 0)
    # Patch offsets cannot wrap around the np.roll boundaries.
    score[:13] = score[-12:] = 0
    score[:, :31] = score[:, -30:] = 0
    return score


def _foot_pair(image, valid):
    # Ground contact has a bright floor immediately below a continuous dark edge.
    contact = (np.roll(image, -2, axis=0) - np.roll(image, 2, axis=0) > 55).astype(np.float32)
    left = _contact_score(image, valid, -1, contact)
    right = _contact_score(image, valid, 1, contact)
    neighborhood = cv2.dilate(right, PAIR_WINDOW)
    paired = np.minimum(left[:, :-SEPARATION], neighborhood[:, SEPARATION:])
    y, x = np.unravel_index(paired.argmax(), paired.shape)
    score = float(paired[y, x])
    if score < 0.34:
        return None

    x0 = x + SEPARATION - LATERAL_TOLERANCE
    x1 = x + SEPARATION + LATERAL_TOLERANCE + 1
    y0 = y - LONGITUDINAL_TOLERANCE
    y1 = y + LONGITUDINAL_TOLERANCE + 1
    window = right[y0:y1, x0:x1]
    ry, rx = np.unravel_index(window.argmax(), window.shape)
    far = (GRID_X[:, :paired.shape[1]] - x) ** 2 + (GRID_Y - y) ** 2 > (0.15 * SCALE) ** 2
    rival = float(np.where(far, paired, 0).max())
    return (x + x0 + rx) / 2, (y + y0 + ry) / 2, score, rival


def fit_ring_feet(gray, matrix, position, rotation, ground_z, bounds):
    """Return the ring's map x/y only when both current ground edges agree."""
    height = position[2] - ground_z
    lower, upper = bounds
    if height <= 0.75 or height > 2.15:
        return None
    if np.any(position[:2] < lower - [RANGE, HALF_WIDTH]) or np.any(position[:2] > upper + [RANGE, HALF_WIDTH]):
        return None

    matches = []
    for direction in (-1, 1):
        pair = _foot_pair(*_ground_view(gray, matrix, position, rotation, ground_z, direction))
        if pair is not None:
            x, y, score, rival = pair
            # The near contact is half the 10.5 cm tube thickness from the ring plane.
            center = (position[0] + direction * (RANGE - y / SCALE + 0.0525),
                      position[1] + HALF_WIDTH - x / SCALE)
            matches.append((score, rival, center))
    if not matches:
        return None

    matches.sort(reverse=True)
    score, rival, center = matches[0]
    if len(matches) > 1:
        rival = max(rival, matches[1][0])
    xy = np.asarray(center)
    if score - rival < 0.10 or np.any(xy < lower) or np.any(xy > upper):
        return None
    return center, score
