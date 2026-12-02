"""Match the visible edges of the Task 5 structures in the downward image."""

from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from qr_geometry import OPTICAL_TO_CAMERA, quaternion_to_matrix, rpy_to_matrix

from .middle_gate import fit_middle_gate


@dataclass(frozen=True)
class PassageDetection:
    kind: str
    index: int
    center: tuple
    confidence: float


def sample_edge_distance(distance, pixels, depth):
    height, width = distance.shape
    u, v = np.rint(pixels).astype(int).transpose(2, 0, 1)
    in_frame = (depth > 0.1) & (u >= 3) & (u < width - 3) & (v >= 3) & (v < height - 3)
    values = distance[np.clip(v, 0, height - 1), np.clip(u, 0, width - 1)]
    return np.where(in_frame, values, np.inf)


def edge_score(distance, tolerance=6.0):
    # Out-of-image samples count as missing evidence.
    return np.maximum(0.0, 1.0 - distance / tolerance).mean(axis=1)


def visible_mean(values, distance, minimum):
    """Average the visible samples only when enough of the template is visible."""
    visible = np.isfinite(distance)
    count = visible.sum(axis=1)
    total = np.where(visible, values, 0.0).sum(axis=1)
    return np.divide(total, count, out=np.zeros_like(total, dtype=float), where=count >= minimum)


class PassageDetector:
    """Use nominal map regions to associate targets and image edges to locate them."""

    def __init__(self, map_offset=(9.5, 4.0, 0.0), gate_center_height=1.0):
        self.offset = np.asarray(map_offset, dtype=float)
        self.gate_center_height = gate_center_height
        self.gate2_approach_observations = deque(maxlen=3)
        self.last_gate2_image_stamp = None
        # Search slightly beyond the nominal layout to allow map-origin error.
        gate1_x = np.linspace(-1.12, 0.12, 63)
        gate2_x = np.linspace(1.88, 2.12, 13)
        self.gate_centers = [np.array([(x, y, gate_center_height)
                                       for x in xs for y in (-0.5, -1.5, -2.5)])
                             for xs in (gate1_x, gate2_x)]
        self.ring_centers = np.array([(x, y, 1.2)
                                      for x in np.linspace(-1.15, 1.65, 71)
                                      for y in np.linspace(-5.45, -3.55, 51)])

    def detect(self, frame, camera_matrix, drone_position, drone_quaternion,
               camera_translation, camera_rpy, *, image_stamp=None):
        matrix = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
        if not np.isfinite(matrix).all() or min(matrix[0, 0], matrix[1, 1]) <= 0:
            raise ValueError("passage detection requires calibrated focal lengths")
        map_from_base = quaternion_to_matrix(drone_quaternion)
        camera_position = np.asarray(drone_position) + map_from_base @ camera_translation
        map_from_optical = map_from_base @ rpy_to_matrix(camera_rpy) @ OPTICAL_TO_CAMERA
        if not np.isfinite(camera_position).all() or not np.isfinite(map_from_optical).all():
            raise ValueError("passage detection requires a finite camera pose")

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 18, 36)
        distance = cv2.distanceTransform(cv2.bitwise_not(edges), cv2.DIST_L2, 3)

        def distances(points):
            optical = (points - camera_position) @ map_from_optical
            depth = optical[..., 2]
            homogeneous = optical @ matrix.T
            pixels = homogeneous[..., :2] / np.maximum(depth[..., None], 0.1)
            return sample_edge_distance(distance, pixels, depth)

        detections = []
        for index, centers in enumerate(self.gate_centers, 1):
            centers_map = centers + self.offset
            scores = self.gate_scores(centers_map, camera_position, distances)
            best = int(np.argmax(scores))
            # Reject competing door types or positions in the same x band.
            competing = ((centers[:, 1] != centers[best, 1])
                         | (abs(centers[:, 0] - centers[best, 0]) > 0.12))
            gate = None
            if scores[best] >= 0.52 and scores[best] - scores[competing].max() >= 0.10:
                gate = PassageDetection("gate", index, tuple(centers_map[best]), float(scores[best]))
            if index == 2 and image_stamp is not None:
                gate = self._detect_middle_gate_nearby(
                    gate, image_stamp, gray, matrix, camera_position, map_from_optical)
            if gate is not None:
                detections.append(gate)

        # At high altitude the feet are only a few pixels wide, so unrelated
        # edges can bias the center even when the template scores well.
        if camera_position[2] - self.offset[2] <= 4.0:
            centers_map = self.ring_centers + self.offset
            scores = self.ring_scores(centers_map, camera_position, distances)
            best = int(np.argmax(scores))
            far = np.linalg.norm(centers_map[:, :2] - centers_map[best, :2], axis=1) > 0.18
            if scores[best] >= 0.38 and scores[best] - scores[far].max() >= 0.10:
                detections.append(PassageDetection("ring", 1, tuple(centers_map[best]),
                                                   float(scores[best])))
        return detections

    def _detect_middle_gate_nearby(self, gate, stamp, gray, matrix, position, rotation):
        history = self.gate2_approach_observations
        previous_stamp = self.last_gate2_image_stamp
        if previous_stamp is not None and stamp < previous_stamp:
            history.clear()
        self.last_gate2_image_stamp = stamp

        if gate is not None:
            x, y, _ = gate.center
            if stamp != previous_stamp and position[0] < x - 0.23:
                history.append((stamp, x, y))
            return gate

        # Require two distinct approach images. Their estimates only constrain
        # the search region and cannot produce a detection by themselves.
        recent = [(x, y) for seen, x, y in history if 0 < stamp - seen <= 12.0]
        if len(recent) < 2:
            return None
        xs, lanes = np.asarray(recent).T
        lane = self.offset[1] - 1.5
        if np.any(lanes != lane) or np.ptp(xs) > 0.08:
            return None
        reference_x = float(np.median(xs))
        if abs(position[0] - reference_x) > 0.23 or abs(position[1] - lane) > 0.35:
            return None

        match = fit_middle_gate(gray, matrix, position, rotation, self.offset[2])
        if match is None:
            return None
        (x, y), score = match
        if abs(x - reference_x) > 0.10 or abs(y - lane) > 0.10:
            return None
        center = (float(x), float(y), self.gate_center_height + self.offset[2])
        return PassageDetection("gate", 2, center, score)

    def gate_scores(self, centers, camera_position, distances):
        # The outer openings each have one door segment, the middle one has two.
        faces = centers.copy()
        faces[:, 2] = self.offset[2]
        wall = np.linspace(0.53, 1.18, 24)
        gap = np.linspace(0.34, 0.12, 12)
        y_samples = np.r_[wall, gap, -wall, -gap]
        # y increases to the left when looking along map +x.
        center_y = centers[:, 1]
        left, right = center_y == center_y.max(), center_y == center_y.min()
        samples = np.column_stack((np.zeros(len(y_samples)), y_samples, np.zeros(len(y_samples))))
        face_scores = []
        for face_x in (-0.1, 0.1):
            edge = distances(faces[:, None, :] + samples + [face_x, 0.0, 0.0])
            pos_wall, pos_gap, neg_wall, neg_gap = np.split(edge, [24, 36, 60], axis=1)
            # Allow for projection error from MAVROS pose and attitude during flight.
            pos = (visible_mean(np.maximum(0.0, 1.0 - pos_wall / 10.0), pos_wall, 10)
                   * visible_mean(pos_gap > 6, pos_gap, 6))
            neg = (visible_mean(np.maximum(0.0, 1.0 - neg_wall / 10.0), neg_wall, 10)
                   * visible_mean(neg_gap > 6, neg_gap, 6))
            face_scores.append(np.where(left, neg, np.where(right, pos, np.minimum(pos, neg))))

        # From inside the opening the bottom of the wall's end face remains
        # visible even when the long edges on either face are occluded.
        dx = camera_position[0] - centers[:, 0]
        before, after = face_scores
        end_x = np.linspace(-0.08, 0.08, 13)
        end = np.column_stack((end_x, np.full(len(end_x), 0.5), np.zeros(len(end_x))))
        pos_distance = distances(faces[:, None, :] + end)
        pos_end = visible_mean(np.maximum(0.0, 1.0 - pos_distance / 6.0), pos_distance, 7)
        end[:, 1] = -0.5
        neg_distance = distances(faces[:, None, :] + end)
        neg_end = visible_mean(np.maximum(0.0, 1.0 - neg_distance / 6.0), neg_distance, 7)
        near = np.where(left, neg_end, np.where(right, pos_end, np.minimum(pos_end, neg_end)))
        # Require a longer edge as well, so a short isolated line cannot
        # identify a door or its type on its own.
        near = np.minimum(near, np.maximum(before, after))
        return np.where(dx < -0.18, before, np.where(dx > 0.18, after, near))

    @staticmethod
    def ring_scores(centers, camera_position, distances):
        faces = centers.copy()
        faces[:, 0] += np.where(camera_position[0] < centers[:, 0], -0.0525, 0.0525)
        # The bottom beam and both feet at known heights resolve the top-down ambiguity.
        ys = np.r_[np.linspace(-0.40, 0.40, 21),
                   np.linspace(-0.597, -0.508, 7), np.linspace(0.508, 0.597, 7)]
        zs = np.repeat([-0.48, -1.2, -1.2], [21, 7, 7])
        points = faces[:, None, :] + np.column_stack((np.zeros(len(ys)), ys, zs))
        beam, left, right = np.split(distances(points), [21, 28], axis=1)
        return np.minimum.reduce([edge_score(beam), edge_score(left), edge_score(right)])
