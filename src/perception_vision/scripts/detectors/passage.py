"""Match the visible edges of the Task 5 structures in the downward image."""

from collections import deque
from dataclasses import dataclass
from itertools import product
from math import hypot, radians

import cv2
import numpy as np

from qr_geometry import OPTICAL_TO_CAMERA, quaternion_to_matrix, rpy_to_matrix
from .ring_feet import fit_ring_feet

from .middle_gate import fit_middle_gate


GATE_SCORE_MIN = 0.52
GATE_MARGIN_MIN = 0.10
GATE1_APPROACH_YAW = tuple(rpy_to_matrix((0.0, 0.0, radians(angle)))
                           for angle in (-3.0, -2.25, -1.5, 1.5, 2.25, 3.0))
GATE1_CROSS_YAW = np.array([rpy_to_matrix((0.0, 0.0, radians(angle))) for angle in range(-6, 7)])
GATE2_APPROACH_PITCH = rpy_to_matrix((0.0, radians(-1.30), 0.0))
GATE2_RETRY_SCORE_MIN = 0.68
GATE2_ATTITUDE_CORRECTIONS = tuple(
    tuple(rpy_to_matrix(tuple(map(radians, rpy))) for rpy in group)
    for group in (
        ((0.0, -1.0, 2.4), (0.0, -1.0, -2.4)),
        ((0.9, -1.3, 2.1), (-0.9, -1.3, -2.1)),
        ((0.9, -1.35, 3.5), (0.9, -1.35, -3.5)),
    )
)
GATE2_ATTITUDE_HYPOTHESES = tuple((0.0, group) for group in GATE2_ATTITUDE_CORRECTIONS)
GATE2_LOW_HYPOTHESES = GATE2_ATTITUDE_HYPOTHESES + tuple(
    (height, GATE2_ATTITUDE_CORRECTIONS[-1]) for height in (0.09, 0.06, 0.12)
)
GATE2_OBSERVATION_YAW = tuple(rpy_to_matrix((radians(0.9), 0.0, radians(yaw)))
                             for yaw in (-4.0, 4.0))
GATE2_CROSS_ATTITUDE = tuple(rpy_to_matrix((radians(0.25), radians(-0.55), radians(yaw)))
                             for yaw in (2.5, -2.5))
GATE2_CROSS_HYPOTHESES = tuple((height, GATE2_CROSS_ATTITUDE) for height in (0.10, 0.14, 0.06))
GATE2_CLIPPED_ATTITUDE = tuple(
    rpy_to_matrix(tuple(map(radians, (roll, -0.70, yaw))))
    for roll, yaw in ((-0.4, 1.5), (0.4, -1.5))
)
GATE2_CLIPPED_HYPOTHESES = tuple((height, GATE2_CLIPPED_ATTITUDE) for height in (0.09, 0.11, 0.07))
GATE_GAP_X, GATE_GAP_Y = np.meshgrid(
    np.linspace(-0.23, 0.23, 19), np.linspace(-0.34, 0.34, 29), indexing="ij"
)
GATE_GAP_POINTS = np.stack((GATE_GAP_X, GATE_GAP_Y, np.zeros_like(GATE_GAP_X)), axis=-1)

SIDE_GATE_CORRECTIONS = np.array(sorted(
    product((0.0, -0.03, 0.03), (0.0, 0.06, 0.12, 0.18), (0.0, -1.5, 1.5), (0.0, -1.5, 1.5)),
    key=lambda c: (np.count_nonzero((c[0], c[2], c[3])), abs(c[1] - 0.09)),
))
SIDE_GATE_REFINEMENT = np.vstack((np.eye(4), -np.eye(4))) * [0.015, 0.03, 0.75, 0.75]
SIDE_GATE_CORRECTION_MIN = np.array([-0.06, -0.06, -3.0, -3.0])
SIDE_GATE_CORRECTION_MAX = np.array([0.06, 0.24, 3.0, 3.0])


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


def occlusion_masked_distance(gray, edges=None):
    # A black mask supplies neither a wall edge nor evidence of a clear opening.
    dark = (gray <= 3).astype(np.uint8)
    if not dark.any():
        return None
    dark = cv2.dilate(dark, np.ones((7, 7), np.uint8)) != 0
    edges = cv2.Canny(gray, 18, 36) if edges is None else edges.copy()
    edges[dark] = 0
    distance = cv2.distanceTransform(cv2.bitwise_not(edges), cv2.DIST_L2, 3)
    distance[dark] = np.inf
    return distance


def edge_score(distance, tolerance=6.0):
    # Out-of-image samples count as missing evidence.
    return np.maximum(0.0, 1.0 - distance / tolerance).mean(axis=1)


def visible_mean(values, distance, minimum):
    """Average the visible samples only when enough of the template is visible."""
    visible = np.isfinite(distance)
    count = visible.sum(axis=1)
    total = np.where(visible, values, 0.0).sum(axis=1)
    return np.divide(total, count, out=np.zeros_like(total, dtype=float), where=count >= minimum)


def gate_score_margin(centers, scores, best):
    competing = ((centers[:, 1] != centers[best, 1])
                 | (abs(centers[:, 0] - centers[best, 0]) > 0.12))
    return scores[best] - scores[competing].max()


class PassageDetector:
    """Use nominal map regions to associate targets and image edges to locate them."""

    def __init__(self, map_offset=(9.5, 4.0, 0.0), gate_center_height=1.0):
        self.offset = np.asarray(map_offset, dtype=float)
        self.gate_center_height = gate_center_height
        self.gate_approach_observations = (deque(maxlen=3), deque(maxlen=3))
        self.last_image_stamp = None
        self.side_gate_corrections = [None, None]
        self.gate_lane_locks = [None, None]
        self.gate1_approach_observation = None
        self.gate2_recovery_observation = None
        self.gate2_approach_observation = None
        # Search slightly beyond the nominal layout to allow map-origin error.
        gate1_x = np.linspace(-1.12, 0.12, 63)
        gate2_x = np.linspace(1.88, 2.12, 13)
        self.gate_centers = [np.array([(x, y, gate_center_height)
                                       for x in xs for y in (-0.5, -1.5, -2.5)])
                             for xs in (gate1_x, gate2_x)]
        self.gate2_reference_x = float(self.gate_centers[1][:, 0].mean() + self.offset[0])
        self.ring_centers = np.array([(x, y, 1.2)
                                      for x in np.linspace(-1.15, 1.65, 71)
                                      for y in np.linspace(-5.45, -3.55, 51)])
        xy = self.ring_centers[:, :2] + self.offset[:2]
        self.ring_bounds = np.array([xy.min(axis=0), xy.max(axis=0)])

    def detect(self, frame, camera_matrix, drone_position, drone_quaternion,
               camera_translation, camera_rpy, *, image_stamp=None):
        matrix = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
        if not np.isfinite(matrix).all() or min(matrix[0, 0], matrix[1, 1]) <= 0:
            raise ValueError("passage detection requires calibrated focal lengths")
        map_from_base = quaternion_to_matrix(drone_quaternion)
        drone_position = np.asarray(drone_position)
        base_from_camera = rpy_to_matrix(camera_rpy)
        camera_position = drone_position + map_from_base @ camera_translation
        map_from_optical = map_from_base @ base_from_camera @ OPTICAL_TO_CAMERA
        if not np.isfinite(camera_position).all() or not np.isfinite(map_from_optical).all():
            raise ValueError("passage detection requires a finite camera pose")

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 18, 36)
        distance = cv2.distanceTransform(cv2.bitwise_not(edges), cv2.DIST_L2, 3)
        gate_distance = occlusion_masked_distance(gray, edges)

        def distances(points, position=camera_position, rotation=map_from_optical, observed=None):
            optical = (points - position[..., None, :]) @ rotation
            depth = optical[..., 2]
            homogeneous = optical @ matrix.T
            pixels = homogeneous[..., :2] / np.maximum(depth[..., None], 0.1)
            return sample_edge_distance(distance if observed is None else observed, pixels, depth)

        def gate_distances(points, position=camera_position, rotation=map_from_optical):
            return distances(points, position, rotation, gate_distance)

        previous_stamp = self.last_image_stamp
        if image_stamp is not None:
            if previous_stamp is not None and image_stamp < previous_stamp:
                for history in self.gate_approach_observations:
                    history.clear()
                self.side_gate_corrections[:] = [None, None]
                self.gate_lane_locks[:] = [None, None]
                self.gate1_approach_observation = None
                self.gate2_recovery_observation = None
                self.gate2_approach_observation = None
            self.last_image_stamp = image_stamp

        detections = []
        for index, centers in enumerate(self.gate_centers, 1):
            centers_map = centers + self.offset
            scores = self.gate_scores(centers_map, camera_position, gate_distances)
            best = int(np.argmax(scores))
            margin = gate_score_margin(centers, scores, best)
            retry = False
            confirmed_by_track = False
            if index == 2 and image_stamp is not None:
                distance_to_gate = self.gate2_reference_x - camera_position[0]
                approaching = 0.80 <= distance_to_gate <= 1.85
                retry = approaching and scores[best] < GATE_SCORE_MIN
                # Pitch error can also give the front search boundary a high score.
                at_front_limit = (approaching and centers[best, 0] == centers[0, 0]
                                  and scores[best] >= GATE_SCORE_MIN and margin >= GATE_MARGIN_MIN)
                if retry or at_front_limit:
                    shifted_base = map_from_base @ GATE2_APPROACH_PITCH
                    shifted_position = drone_position + shifted_base @ camera_translation
                    shifted_rotation = shifted_base @ base_from_camera @ OPTICAL_TO_CAMERA

                    def shifted_projection(points):
                        return gate_distances(points, position=shifted_position, rotation=shifted_rotation)

                    shifted_scores = self.gate_scores(centers_map, shifted_position, shifted_projection)
                    shifted_best = int(np.argmax(shifted_scores))
                    shifted_margin = gate_score_margin(centers, shifted_scores, shifted_best)
                    same_lane = centers[shifted_best, 1] == centers[best, 1]
                    interior = centers[0, 0] < centers[shifted_best, 0] < centers[-1, 0]
                    if retry or (same_lane and interior and shifted_scores[shifted_best] >= GATE_SCORE_MIN
                                 and shifted_margin >= GATE_MARGIN_MIN):
                        scores, best, margin = shifted_scores, shifted_best, shifted_margin
                middle = self.offset[1] - 1.5
                recent = [(x, lane) for seen, x, lane in self.gate_approach_observations[1]
                          if 0 < image_stamp - seen <= 0.85]
                has_middle_track = (len(recent) >= 2
                                    and all(lane == middle and abs(x - self.gate2_reference_x) <= 0.10
                                            for x, lane in recent))
                tracked_approach = (has_middle_track and 0.55 <= distance_to_gate < 0.95
                                    and scores[best] < GATE_SCORE_MIN)
                low_approach = (0.39 <= distance_to_gate < 0.80
                                and camera_position[2] - self.offset[2] <= 1.35
                                and scores[best] < GATE_SCORE_MIN)
                observation_approach = (0.66 <= distance_to_gate <= 1.20
                                        and 1.70 <= camera_position[2] - self.offset[2] <= 2.50
                                        and scores[best] < GATE_SCORE_MIN)
                cross_approach = (0.23 <= distance_to_gate < 0.85
                                  and camera_position[2] - self.offset[2] <= 1.65
                                  and scores[best] < GATE_SCORE_MIN)
                clipped_approach = (has_middle_track and gate_distance is None
                                    and 0.80 <= distance_to_gate <= 1.10
                                    and 1.55 <= camera_position[2] - self.offset[2] <= 1.90
                                    and scores[best] < GATE_SCORE_MIN)
                extra_retry = low_approach or observation_approach or cross_approach
                regular_retry = retry and scores[best] < GATE2_RETRY_SCORE_MIN
                if (image_stamp != previous_stamp
                        and (regular_retry or tracked_approach or extra_retry or clipped_approach)
                        and edges.any()):
                    standard_search = GATE2_LOW_HYPOTHESES if low_approach else GATE2_ATTITUDE_HYPOTHESES
                    search = standard_search if regular_retry or tracked_approach or low_approach else ()
                    if observation_approach:
                        # Near level flight, the usual nose-down correction can worsen a yaw error.
                        search += ((0.0, GATE2_OBSERVATION_YAW),)
                    if cross_approach:
                        # Below the observation height, the lower wall edges
                        # move together with small height and attitude errors.
                        search += GATE2_CROSS_HYPOTHESES
                    tracked_x = [x for x, _ in recent] if tracked_approach else ()
                    match = self._retry_gate2_attitude(
                        centers_map, drone_position, map_from_base, camera_translation, base_from_camera,
                        gate_distances, tracked_x, search,
                    )
                    if match is None and clipped_approach:
                        # Keep the confirmed opening and fit both walls even
                        # when one ground edge meets the top of the image.
                        match = self._retry_gate2_attitude(
                            centers_map, drone_position, map_from_base, camera_translation, base_from_camera,
                            gate_distances, [x for x, _ in recent], GATE2_CLIPPED_HYPOTHESES,
                            allow_clipped=True,
                        )
                    if match is not None:
                        retry = retry or extra_retry
                        scores, best, margin = match
                        confirmed_by_track = has_middle_track and all(
                            abs(centers_map[best, 0] - x) <= 0.08 for x, _ in recent)
                if not retry:
                    self.gate2_approach_observation = None
            gate = None
            if scores[best] >= GATE_SCORE_MIN and margin >= GATE_MARGIN_MIN:
                center = centers_map[best]
                side_opening = center[1] != self.offset[1] - 1.5
                if not side_opening or not self._gate_gap_has_wall(center, gate_distances):
                    gate = PassageDetection("gate", index, tuple(center), float(scores[best]))
                if gate is not None and image_stamp is not None:
                    # A map gate cannot change lanes. Once two recent images
                    # agree, keep the established lane through departure and
                    # later states to reject unrelated floor edges.
                    reference = self._gate_approach_reference(
                        index, image_stamp, max_age=12.0
                    )
                    if reference is not None:
                        self.gate_lane_locks[index - 1] = reference[1]
                    locked_lane = self.gate_lane_locks[index - 1]
                    if locked_lane is not None and gate.center[1] != locked_lane:
                        gate = None
            if retry and not confirmed_by_track:
                gate = self._confirm_gate2_approach(image_stamp, previous_stamp, gate)
            if image_stamp is not None:
                gate = self._detect_gate_nearby(index, gate, image_stamp, previous_stamp,
                                                gray, matrix, camera_position, map_from_optical, gate_distances)
                if index == 1 and gate is None and image_stamp != previous_stamp:
                    gate = self._recover_gate1_cross(image_stamp, camera_position, map_from_optical,
                                                     gate_distances)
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
            else:
                feet = fit_ring_feet(gray, matrix, camera_position, map_from_optical,
                                     self.offset[2], self.ring_bounds)
                if feet is not None:
                    (x, y), confidence = feet
                    height = self.ring_centers[0, 2] + self.offset[2]
                    center = (float(x), float(y), float(height))
                    detections.append(PassageDetection("ring", 1, center, confidence))
        return detections

    def _retry_gate2_attitude(self, centers, drone_position, map_from_base, camera_translation,
                              base_from_camera, distances, tracked_x, search, *, allow_clipped=False):
        middle = self.offset[1] - 1.5
        # Compare both yaw signs for each height and attitude hypothesis.
        for height, corrections in search:
            matches = []
            for correction in corrections:
                corrected_base = map_from_base @ correction
                position = drone_position + corrected_base @ camera_translation + [0., 0., height]
                rotation = corrected_base @ base_from_camera @ OPTICAL_TO_CAMERA

                def sample(points):
                    return distances(points, position, rotation)

                if allow_clipped:
                    scores = self.gate_scores(centers, position, sample, middle_wall_minimum=3,
                                              require_long_wall=True)
                else:
                    scores = self.gate_scores(centers, position, sample)
                best = int(np.argmax(scores))
                x, lane, _ = centers[best]
                if (lane != middle or abs(position[1] - lane) > 0.40
                        or abs(x - self.gate2_reference_x) > 0.10
                        or scores[best] < GATE2_RETRY_SCORE_MIN
                        or any(abs(x - anchor_x) > 0.08 for anchor_x in tracked_x)):
                    continue
                margin = gate_score_margin(self.gate_centers[1], scores, best)
                if margin >= 0.12 and not self._gate_gap_has_wall(centers[best], sample):
                    matches.append((scores, best, margin))
            if matches:
                return max(matches, key=lambda match: match[0][match[1]])
        return None

    def _gate_approach_reference(self, index, stamp, max_age):
        # Start with two distinct approach images. Their estimates only constrain
        # the search region and cannot produce a detection by themselves.
        history = self.gate_approach_observations[index - 1]
        recent = [(x, y) for seen, x, y in history if 0 < stamp - seen <= max_age]
        if len(recent) < 2:
            return None
        xs, lanes = np.asarray(recent).T
        lane = lanes[0]
        if np.any(lanes != lane) or np.ptp(xs) > 0.08:
            return None
        return float(np.median(xs)), lane

    def _near_gate_anchor(self, index, stamp, position):
        reference = self._gate_approach_reference(index, stamp, max_age=12.0)
        if reference is None:
            return None
        reference_x, lane = reference
        approach_range = 0.28 if index == 1 else 0.23
        # Both inner wall ends can still be fitted from behind the second
        # middle opening when the two long ground edges no longer match.
        departure_range = 0.50 if index == 2 and lane == self.offset[1] - 1.5 else approach_range
        dx = position[0] - reference_x
        if not -approach_range <= dx <= departure_range or abs(position[1] - lane) > 0.35:
            return None
        return reference

    def _detect_gate_nearby(self, index, gate, stamp, previous_stamp, gray, matrix,
                            position, rotation, distances):
        history = self.gate_approach_observations[index - 1]
        # The first gate's plane is random. Use the approach estimate to reject
        # longitudinal jumps when only a wall end remains in view.
        anchor = self._near_gate_anchor(index, stamp, position)
        if index == 1 and gate is not None and anchor is None:
            # Near the crossing plane a clipped wall can match the other lane
            # even when lateral drift puts the camera outside the near anchor.
            reference = self._gate_approach_reference(index, stamp, max_age=1.0)
            if (reference is not None and -0.65 <= position[0] - reference[0] <= 0.28
                    and gate.center[1] != reference[1]):
                gate = None
        if index == 1 and (gate is not None or anchor is not None):
            self.gate1_approach_observation = None
        if index == 2 and (gate is not None or anchor is not None):
            self.gate2_recovery_observation = None
        if gate is not None:
            x, y, _ = gate.center
            if index == 2 or anchor is None or (abs(x - anchor[0]) <= 0.10 and y == anchor[1]):
                if stamp != previous_stamp and position[0] < x - 0.23:
                    history.append((stamp, x, y))
                return gate

        if anchor is None:
            if index == 1:
                return self._recover_gate1_approach(stamp, previous_stamp, position, rotation, distances)
            return self._recover_gate2(stamp, previous_stamp, gray, matrix, position, rotation, distances)
        reference_x, lane = anchor
        if lane != self.offset[1] - 1.5:
            return self._detect_side_gate(index, reference_x, lane, stamp, position,
                                          rotation, distances)

        tolerance = (0.13, 0.10) if index == 1 else (0.10, 0.10)
        middle = self._detect_middle_gate(index, anchor, tolerance, gray, matrix, position, rotation)
        if middle is not None and index == 2 and stamp != previous_stamp:
            # A new fit confirms the same opening without moving the reference.
            history.append((stamp, reference_x, lane))
        return middle

    def _detect_middle_gate(self, index, reference, tolerance, gray, matrix, position, rotation):
        match = fit_middle_gate(gray, matrix, position, rotation, self.offset[2])
        if match is None:
            return None
        (x, y), score = match
        if abs(x - reference[0]) > tolerance[0] or abs(y - reference[1]) > tolerance[1]:
            return None
        center = (float(x), float(y), self.gate_center_height + self.offset[2])
        return PassageDetection("gate", index, center, score)

    def _recover_gate1_approach(self, stamp, previous_stamp, position, rotation, distances):
        if stamp == previous_stamp:
            return None
        previous = self.gate1_approach_observation
        current = self._fit_gate1_approach(position, rotation, distances)
        self.gate1_approach_observation = (stamp, current) if current is not None else None
        return self._confirmed_gate_observation(previous, stamp, current)

    def _recover_gate1_cross(self, stamp, position, rotation, distances):
        reference = self._gate_approach_reference(1, stamp, max_age=7.0)
        if reference is None:
            return None
        reference_x, lane = reference
        middle = self.offset[1] - 1.5
        if (lane == middle or not 0.20 <= reference_x - position[0] <= 0.65
                or abs(position[1] - lane) > 0.75):
            return None

        # Use normal observations to constrain the plane. Every lane competes
        # under the same yaw hypotheses and must be supported by the current image.
        centers = self.gate_centers[0] + self.offset
        centers = centers[np.abs(centers[:, 0] - reference_x) <= 0.10]
        rivals = centers[:, 1] != lane
        rotations = GATE1_CROSS_YAW @ rotation
        candidates = np.tile(centers, (len(rotations), 1))
        repeated = np.repeat(rotations, len(centers), axis=0)

        def sample(points):
            return distances(points, position, repeated)

        scores = self.gate_scores(candidates, position, sample).reshape(len(rotations), len(centers))
        row, col = np.unravel_index(np.where(rivals, -np.inf, scores).argmax(), scores.shape)
        score = float(scores[row, col])
        if score < 0.70 or score - scores[:, rivals].max() < GATE_MARGIN_MIN:
            return None

        def corrected(points):
            return distances(points, position, rotations[row])

        center = centers[col]
        # A short unmasked edge can score highly by itself. Require at least
        # three quarters of the front wall-foot samples to be observable.
        wall_y = lane + np.sign(middle - lane) * np.linspace(0.53, 1.18, 24)
        wall = np.column_stack((np.full(24, center[0] - 0.10), wall_y, np.full(24, self.offset[2])))
        if np.isfinite(corrected(wall[None, :])).sum() < 18 or self._gate_gap_has_wall(center, corrected):
            return None
        return PassageDetection("gate", 1, tuple(center), score)

    def _fit_gate1_approach(self, position, rotation, distances):
        centers = self.gate_centers[0] + self.offset
        ahead = centers[:, 0] - position[0]
        centers = centers[(0.25 <= ahead) & (ahead <= 1.75)]
        if not len(centers):
            return None

        middle = self.offset[1] - 1.5
        matches = {}
        for correction in GATE1_APPROACH_YAW:
            corrected = correction @ rotation

            def sample(points):
                return distances(points, position, corrected)

            scores = self.gate_scores(centers, position, sample, middle_wall_minimum=5)
            best = int(np.argmax(scores))
            x, lane, z = centers[best]
            score = float(scores[best])
            if score < 0.70 or gate_score_margin(centers, scores, best) < GATE_MARGIN_MIN:
                continue
            if lane == middle:
                if (0.80 <= x - position[0] <= 1.55 and abs(position[1] - lane) <= 0.40
                        and not self._gate_gap_has_wall(centers[best], sample)):
                    if lane not in matches or score > matches[lane].confidence:
                        matches[lane] = PassageDetection("gate", 1, (x, lane, z), score)
                continue
            # The outer part of the wall cannot belong to the opposite opening.
            wall_y = lane + np.sign(middle - lane) * np.linspace(1.57, 2.34, 27)
            wall = np.column_stack((np.full(27, x - 0.10), wall_y, np.full(27, self.offset[2])))
            edge = sample(wall[None, :])[0]
            support = np.maximum(0.0, 1.0 - edge / 10.0).sum() / max(11, np.isfinite(edge).sum())
            if support < 0.78 or self._gate_gap_has_wall(centers[best], sample):
                continue
            if lane not in matches or score > matches[lane].confidence:
                matches[lane] = PassageDetection("gate", 1, (x, lane, z), score)

        if not matches and abs(position[1] - middle) <= 0.40:
            hypotheses = []
            for height_delta in (0.08, 0.14):
                shifted = position + np.array([0.0, 0.0, height_delta])
                for correction in GATE1_APPROACH_YAW:
                    corrected = correction @ rotation

                    def sample(points):
                        return distances(points, shifted, corrected)

                    scores = self.gate_scores(centers, shifted, sample, middle_wall_minimum=5)
                    best = int(np.argmax(scores))
                    x, lane, z = centers[best]
                    score = float(scores[best])
                    if (lane == middle and 0.80 <= x - position[0] <= 1.55 and score >= 0.70
                            and gate_score_margin(centers, scores, best) >= GATE_MARGIN_MIN
                            and not self._gate_gap_has_wall(centers[best], sample)):
                        hypotheses.append(PassageDetection("gate", 1, (x, lane, z), score))
            if hypotheses:
                matches[middle] = max(hypotheses, key=lambda gate: gate.confidence)

        ranked = sorted(matches.values(), key=lambda gate: gate.confidence, reverse=True)
        if not ranked or (len(ranked) > 1 and ranked[0].confidence - ranked[1].confidence < GATE_MARGIN_MIN):
            return None
        return ranked[0]

    def _confirm_gate2_approach(self, stamp, previous_stamp, current):
        if stamp == previous_stamp:
            return None
        previous = self.gate2_approach_observation
        self.gate2_approach_observation = (stamp, current) if current is not None else None
        return self._confirmed_gate_observation(previous, stamp, current)

    def _recover_gate2(self, stamp, previous_stamp, gray, matrix, position, rotation, distances):
        # Repeating a buffered image must not count as a second observation.
        if stamp == previous_stamp:
            return None
        previous = self.gate2_recovery_observation
        current = self._unanchored_gate2(stamp, gray, matrix, position, rotation, distances)
        self.gate2_recovery_observation = (stamp, current) if current is not None else None
        return self._confirmed_gate_observation(previous, stamp, current)

    @staticmethod
    def _confirmed_gate_observation(previous, stamp, current):
        if current is None or previous is None or not 0.0 < stamp - previous[0] <= 0.45:
            return None
        x, y, _ = current.center
        old_x, old_y, _ = previous[1].center
        return current if hypot(x - old_x, y - old_y) <= 0.08 else None

    def _unanchored_gate2(self, stamp, gray, matrix, position, rotation, distances):
        # The second gate has a fixed map plane. The calibrated pose associates
        # the two independent geometric observations with that gate and lane.
        reference_x = self.gate2_reference_x
        lanes = self.gate_centers[1][:3, 1] + self.offset[1]
        lane = min(lanes, key=lambda y: abs(position[1] - y))
        if abs(position[1] - lane) > 0.28:
            return None
        dx = position[0] - reference_x
        if lane == self.offset[1] - 1.5:
            if not -0.23 <= dx <= 0.50:
                return None
            return self._detect_middle_gate(2, (reference_x, lane), (0.08, 0.08),
                                            gray, matrix, position, rotation)
        if abs(dx) > 0.20:
            return None
        return self._detect_side_gate(2, reference_x, lane, stamp, position, rotation,
                                      distances, track_correction=False)

    def _detect_side_gate(self, index, reference_x, lane, stamp, position, rotation, distances,
                          *, track_correction=True):
        centers = self.gate_centers[index - 1] + self.offset
        radius = 0.10001 if index == 1 else 0.06001
        centers = centers[abs(centers[:, 0] - reference_x) <= radius]
        rivals = centers[:, 1] != lane

        def evaluate(corrections):
            dy, dz, rx, ry = corrections.T
            zero = np.zeros(len(corrections))
            cameras = position + np.column_stack((zero, dy, dz))
            rotations = [cv2.Rodrigues(angles)[0]
                         for angles in np.radians(np.column_stack((rx, ry, zero)))]
            camera = np.repeat(cameras, len(centers), axis=0)
            optical = np.repeat(rotation @ np.asarray(rotations), len(centers), axis=0)

            def sample(points):
                return distances(points, camera, optical)

            points = np.tile(centers, (len(corrections), 1))
            return self._side_gate_scores(points, camera, sample).reshape(len(corrections), -1)

        def neighbors(correction, scale):
            return np.clip(correction + scale * SIDE_GATE_REFINEMENT,
                           SIDE_GATE_CORRECTION_MIN, SIDE_GATE_CORRECTION_MAX)

        def accept(corrections, scores, minimum, margin):
            row, col = np.unravel_index(scores.argmax(), scores.shape)
            score = scores[row, col]
            if rivals[col] or score < minimum or score - scores[:, rivals].max() < margin:
                return None
            if index == 1 and self._gate_gap_has_wall(centers[col], distances):
                return None
            if track_correction:
                self.side_gate_corrections[index - 1] = stamp, lane, corrections[row]
            return PassageDetection("gate", index, tuple(centers[col]), float(score))

        def refine(corrections, scores):
            best_row = np.unravel_index(scores.argmax(), scores.shape)[0]
            refined = neighbors(corrections[best_row], 1.0)
            return np.vstack((corrections, refined)), np.vstack((scores, evaluate(refined)))

        warm = self.side_gate_corrections[index - 1] if track_correction else None
        coarse = SIDE_GATE_CORRECTIONS[:20]
        if warm is not None and warm[1] == lane and 0 < stamp - warm[0] <= 0.6:
            nearby = np.vstack((warm[2], neighbors(warm[2], 0.67)))
            gate = accept(nearby, evaluate(nearby), 0.58, 0.12)
            if gate is not None:
                return gate
            coarse = np.vstack((nearby, coarse))

        # Keep the candidate planes and lanes fixed while allowing small pose errors.
        # Every lane is scored with the same bounded set of corrections.
        corrections, scores = refine(coarse, evaluate(coarse))
        gate = accept(corrections, scores, 0.58, 0.12)
        if gate is not None:
            return gate
        remaining = SIDE_GATE_CORRECTIONS[20:]
        corrections, scores = refine(np.vstack((corrections, remaining)),
                                    np.vstack((scores, evaluate(remaining))))
        return accept(corrections, scores, 0.52, 0.10)

    def _gate_gap_has_wall(self, center, distances):
        # A clipped wall can match the side template on either side of the
        # actual opening. Look for a wall edge spanning the proposed gap.
        # Sweep across both faces and nearby x offsets to allow projection error.
        ground = np.array([center[0], center[1], self.offset[2]])
        points = ground + GATE_GAP_POINTS.reshape(-1, 3)
        edge = distances(points[None, ...]).reshape(GATE_GAP_POINTS.shape[:2])
        evidence = np.maximum(0.0, 1.0 - edge / 5.0)
        visible = np.isfinite(edge).sum(axis=1)
        return bool(np.any(evidence.sum(axis=1) >= 0.26 * np.maximum(15, visible)))

    def _side_gate_scores(self, centers, camera, sample):
        baseline = self.gate_scores(centers, camera, sample)
        ground = centers.copy()
        ground[:, 2] = self.offset[2]
        dx = camera[:, 0] - centers[:, 0]
        lane_y = centers[:, 1]
        sides = []
        for sign, required in ((1, lane_y < lane_y.max()), (-1, lane_y > lane_y.min())):
            cap_visible = sign * (camera[:, 1] - lane_y) < 0.5
            corners = []
            for face in (-1, 1):
                height = np.linspace(0.015, 0.47, 31)
                points = np.column_stack((np.full(len(height), face * 0.1),
                                          np.full(len(height), sign * 0.5), height))
                edge = sample(ground[:, None, :] + points)
                corner = visible_mean(np.maximum(0.0, 1.0 - edge / 10.0), edge, 10)
                corners.append(np.where(cap_visible & (dx * face <= 0.1), corner, 0.0))
            end_x = np.linspace(-0.08, 0.08, 13)
            end = np.column_stack((end_x, np.full(len(end_x), sign * 0.5), np.zeros(len(end_x))))
            edge = sample(ground[:, None, :] + end)
            cap = visible_mean(np.maximum(0.0, 1.0 - edge / 6.0), edge, 7)
            sides.append(np.where(required, np.minimum(cap, np.maximum(*corners)), 1.0))
        silhouette = np.minimum(*sides)
        return np.where(abs(dx) <= 0.18, np.maximum(baseline, silhouette), baseline)

    def gate_scores(self, centers, camera_position, distances, *, middle_wall_minimum=10,
                    require_long_wall=False):
        # The outer openings each have one door segment, the middle one has two.
        faces = centers.copy()
        faces[:, 2] = self.offset[2]
        wall = np.linspace(0.53, 1.18, 24)
        gap = np.linspace(0.34, 0.12, 12)
        y_samples = np.r_[wall, gap, -wall, -gap]
        # y increases to the left when looking along map +x.
        center_y = centers[:, 1]
        left, right = center_y == center_y.max(), center_y == center_y.min()
        wall_minimum = np.where(left | right, 10, middle_wall_minimum)
        samples = np.column_stack((np.zeros(len(y_samples)), y_samples, np.zeros(len(y_samples))))
        face_scores = []
        for face_x in (-0.1, 0.1):
            edge = distances(faces[:, None, :] + samples + [face_x, 0.0, 0.0])
            pos_wall, pos_gap, neg_wall, neg_gap = np.split(edge, [24, 36, 60], axis=1)
            # Allow for projection error from MAVROS pose and attitude during flight.
            pos = (visible_mean(np.maximum(0.0, 1.0 - pos_wall / 10.0), pos_wall, wall_minimum)
                   * visible_mean(pos_gap > 6, pos_gap, 6))
            neg = (visible_mean(np.maximum(0.0, 1.0 - neg_wall / 10.0), neg_wall, wall_minimum)
                   * visible_mean(neg_gap > 6, neg_gap, 6))
            middle = np.minimum(pos, neg)
            if require_long_wall:
                long_wall = np.maximum(np.isfinite(pos_wall).sum(axis=1),
                                       np.isfinite(neg_wall).sum(axis=1)) >= 10
                middle = np.where(long_wall, middle, 0.0)
            face_scores.append(np.where(left, neg, np.where(right, pos, middle)))

        # From inside the opening the bottom of the wall's end face remains
        # visible even when the long edges on either face are occluded.
        dx = np.asarray(camera_position)[..., 0] - centers[:, 0]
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
