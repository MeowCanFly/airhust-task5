import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent / "scripts"))

from detectors.passage import PassageDetection, PassageDetector, occlusion_masked_distance, visible_mean
from qr_geometry import OPTICAL_TO_CAMERA, rpy_to_matrix


class PassageDetectorTest(unittest.TestCase):
    def test_partial_template_requires_enough_visible_samples(self):
        distances = np.array([[1.0, 4.0, np.inf], [1.0, np.inf, np.inf], [np.inf] * 3])
        np.testing.assert_allclose(visible_mean(distances > 3, distances, 2), [0.5, 0.0, 0.0])

    def test_clipped_middle_template_still_requires_both_walls(self):
        detector = PassageDetector()
        centers = np.array([[9.0, lane, 1.0] for lane in (3.5, 2.5, 1.5)])
        camera = np.array([7.8, 2.5, 2.1])

        def projection(visible_negative_wall):
            def sample(points):
                distances = np.full(points.shape[:-1], np.inf)
                if points.shape[1] == 72:
                    distances[:, :5] = 0.0
                    distances[:, 36:36 + visible_negative_wall] = 0.0
                    distances[:, 24:36] = 20.0
                    distances[:, 60:72] = 20.0
                return distances
            return sample

        np.testing.assert_array_equal(detector.gate_scores(centers, camera, projection(5)), [0, 0, 0])
        for visible_negative_wall, expected in ((5, [0, 1, 0]), (4, [0, 0, 0])):
            with self.subTest(visible_negative_wall=visible_negative_wall):
                scores = detector.gate_scores(centers, camera, projection(visible_negative_wall),
                                              middle_wall_minimum=5)
                np.testing.assert_array_equal(scores, expected)
        for visible_negative_wall, expected in ((10, 1.0), (9, 0.0), (0, 0.0)):
            with self.subTest(visible_negative_wall=visible_negative_wall):
                scores = detector.gate_scores(centers, camera, projection(visible_negative_wall),
                                              middle_wall_minimum=3, require_long_wall=True)
                self.assertEqual(scores[1], expected)

    def test_black_half_frame_cannot_supply_a_wall_edge_or_clear_gap(self):
        frame = np.full((48, 64), 120, dtype=np.uint8)
        frame[:, :32] = 0
        frame[24:, 48:] = 230

        distance = occlusion_masked_distance(frame)

        self.assertTrue(np.isinf(distance[:, :35]).all())
        self.assertLess(distance[24, 54], 2)

    def test_side_gate_silhouette_requires_wall_on_correct_side(self):
        detector = PassageDetector()
        centers = np.array([[11.5, y, 1.0] for y in (3.5, 2.5, 1.5)])
        for opening, wall_y in ((0, 3.0), (2, 2.0)):
            with self.subTest(opening=opening):
                camera = np.tile([11.5, centers[opening, 1], 1.2], (3, 1))

                def sample(points):
                    return np.where(np.isclose(points[..., 1], wall_y), 0.0, 100.0)

                scores = detector._side_gate_scores(centers, camera, sample)
                expected = np.zeros(3)
                expected[opening] = 1.0
                np.testing.assert_allclose(scores, expected)

    def test_first_side_gate_rejects_solid_wall_across_proposed_opening(self):
        matrix = np.array([[385.36, 0, 320.5], [0, 385.36, 240.5], [0, 0, 1]])
        rpy = [0.0, np.pi / 2, 0.0]
        rotation = rpy_to_matrix(rpy) @ OPTICAL_TO_CAMERA
        position = np.array([8.02, 2.5, 2.2])
        # The wall occupies the high-y side. The visible edge spans the mirror
        # opening and is displaced along x from the pose-projected template.
        points = np.array([[8.72, 2.0, 0.0], [8.72, 4.0, 0.0]])
        rays = (points - position) @ rotation @ matrix.T
        pixels = np.rint(rays[:, :2] / rays[:, 2:3]).astype(int)
        image = np.full((480, 640, 3), 120, dtype=np.uint8)
        cv2.line(image, tuple(pixels[0]), tuple(pixels[1]), (230, 230, 230), 2)

        for lane, visible in ((3.5, False), (1.5, True)):
            with self.subTest(lane=lane):
                detector = PassageDetector()

                def score(centers, *_, **_options):
                    return 0.80 * (np.isclose(centers[:, 0], 8.60) & np.isclose(centers[:, 1], lane))

                with patch.object(detector, "gate_scores", side_effect=score):
                    targets = detector.detect(image, matrix, position, [0, 0, 0, 1],
                                              [0, 0, 0], rpy, image_stamp=10.0)
                self.assertEqual(any(g.kind == "gate" and g.index == 1 for g in targets), visible)
                self.assertEqual(len(detector.gate_approach_observations[0]), int(visible))

    def test_second_side_gate_rejects_solid_wall_across_proposed_opening(self):
        matrix = np.array([[385.36, 0, 320.5], [0, 385.36, 240.5], [0, 0, 1]])
        rpy = [0.0, np.pi / 2, 0.0]
        rotation = rpy_to_matrix(rpy) @ OPTICAL_TO_CAMERA
        position = np.array([10.90, 3.5, 2.2])
        # The wall occupies the low-y side. Its visible edge crosses the
        # would-be y=1.5 opening but leaves y=3.5 clear.
        points = np.array([[11.60, 1.0, 0.0], [11.60, 3.0, 0.0]])
        rays = (points - position) @ rotation @ matrix.T
        pixels = np.rint(rays[:, :2] / rays[:, 2:3]).astype(int)
        image = np.full((480, 640, 3), 120, dtype=np.uint8)
        cv2.line(image, tuple(pixels[0]), tuple(pixels[1]), (230, 230, 230), 2)

        for lane, expected in ((1.5, False), (3.5, True)):
            with self.subTest(lane=lane):
                detector = PassageDetector()

                def score(centers, *_, **_options):
                    return 0.80 * (
                        np.isclose(centers[:, 0], 11.48)
                        & np.isclose(centers[:, 1], lane)
                    )

                with patch.object(detector, "gate_scores", side_effect=score):
                    targets = detector.detect(
                        image,
                        matrix,
                        position,
                        [0, 0, 0, 1],
                        [0, 0, 0],
                        rpy,
                        image_stamp=10.0,
                    )
                self.assertEqual(
                    any(g.kind == "gate" and g.index == 2 for g in targets),
                    expected,
                )
                self.assertEqual(
                    len(detector.gate_approach_observations[1]),
                    int(expected),
                )

    def test_second_gate_cannot_switch_side_after_approach_history(self):
        detector = PassageDetector()
        frame = np.zeros((32, 32, 3), dtype=np.uint8)
        intrinsics = [385, 0, 16, 0, 385, 16, 0, 0, 1]

        def detect(stamp, lane, x):
            def score(centers, *_, **_options):
                return 0.80 * (
                    (len(centers) == len(detector.gate_centers[1]))
                    & np.isclose(centers[:, 0], 11.48)
                    & np.isclose(centers[:, 1], lane)
                )

            with patch.object(detector, "gate_scores", side_effect=score):
                targets = detector.detect(
                    frame,
                    intrinsics,
                    [x, 3.5, 2.0],
                    [0, 0, 0, 1],
                    [0, 0, -0.1],
                    [0, np.pi / 2, 0],
                    image_stamp=stamp,
                )
            return next(
                (target for target in targets
                 if target.kind == "gate" and target.index == 2),
                None,
            )

        self.assertEqual(detect(10.0, 3.5, 10.9).center[1], 3.5)
        self.assertEqual(detect(10.2, 3.5, 10.9).center[1], 3.5)
        self.assertIsNone(detect(10.4, 1.5, 12.4))
        self.assertEqual(detect(0.0, 1.5, 10.9).center[1], 1.5)

    def test_center_gate_on_sitl_approach_with_live_pose(self):
        frame = cv2.imread(str(TEST_DIR / "data/passage_gate2_sitl.png"))
        detections = PassageDetector().detect(
            frame,
            [385.360084, 0.0, 320.5, 0.0, 385.360084, 240.5, 0.0, 0.0, 1.0],
            [10.68, 2.50, 2.10],
            [0.0063, -0.0122, 0.0, -0.9999],
            [0.0, 0.0, -0.1],
            [0.0, 1.5708, 0.0],
        )
        self.assertEqual([("gate", 2)], [(d.kind, d.index) for d in detections])
        x, y, z = detections[0].center
        self.assertAlmostEqual(x, 11.5, delta=0.10)
        self.assertAlmostEqual(y, 2.5)
        self.assertAlmostEqual(z, 1.0)

    def test_gate2_does_not_match_a_black_mask_boundary_as_a_wall(self):
        matrix = np.array([[385.36, 0.0, 320.5], [0.0, 385.36, 240.5], [0.0, 0.0, 1.0]])
        rpy = [0.0, np.pi / 2, 0.0]
        rotation = rpy_to_matrix(rpy) @ OPTICAL_TO_CAMERA
        wall_foot = np.array([[11.4, 1.0, 0.0], [11.6, 1.0, 0.0],
                              [11.6, 3.0, 0.0], [11.4, 3.0, 0.0]])
        for camera_x in (10.75, 11.84):
            for intensity, expected in ((230, [(11.5, 3.5, 1.0)]), (0, [])):
                with self.subTest(camera_x=camera_x, intensity=intensity):
                    camera = np.array([camera_x, 3.5, 1.7])
                    projected = (wall_foot - camera) @ rotation @ matrix.T
                    pixels = np.rint(projected[:, :2] / projected[:, 2:3]).astype(np.int32)
                    frame = np.full((480, 640, 3), 120, dtype=np.uint8)
                    cv2.fillConvexPoly(frame, pixels, (intensity,) * 3)

                    detections = PassageDetector().detect(frame, matrix, camera, [0, 0, 0, 1],
                                                         [0, 0, 0], rpy)
                    self.assertEqual([g.center for g in detections if (g.kind, g.index) == ("gate", 2)],
                                     expected)

    def test_gate1_yaw_recovery_requires_two_recent_agreeing_images(self):
        detector = PassageDetector()
        frame = np.zeros((16, 16, 3), dtype=np.uint8)
        intrinsics = [385, 0, 8, 0, 385, 8, 0, 0, 1]
        recovered = PassageDetection("gate", 1, (8.58, 1.5, 1.0), 0.8)
        other_side = PassageDetection("gate", 1, (8.58, 3.5, 1.0), 0.8)

        def detect(stamp):
            targets = detector.detect(frame, intrinsics, [7.8, 2.5, 2.2], [0, 0, 0, 1],
                                      [0, 0, -0.1], [0, np.pi / 2, 0], image_stamp=stamp)
            return next((g for g in targets if (g.kind, g.index) == ("gate", 1)), None)

        with patch.object(detector, "_fit_gate1_approach", side_effect=[
                recovered, recovered, other_side, other_side, None, recovered]):
            self.assertIsNone(detect(10.0))
            self.assertIsNone(detect(10.0))
            self.assertIsNone(detect(10.6))
            self.assertIsNone(detect(10.8))
            self.assertEqual(detect(11.0), other_side)
            self.assertIsNone(detect(11.2))
            self.assertIsNone(detect(11.4))

    def test_gate1_cross_recovery_rejects_a_high_score_on_a_clipped_wall(self):
        detector = PassageDetector()
        history = detector.gate_approach_observations[0]
        history.extend([(4.0, 8.60, 1.5), (4.2, 8.62, 1.5)])
        camera = np.array([8.15, 1.50, 1.3])

        def score(centers, *_):
            return 0.91 * (np.isclose(centers[:, 0], 8.62) & (centers[:, 1] == 1.5))

        def projection(visible_wall_points):
            def distances(points, *_):
                edge = np.full(points.shape[:-1], 20.0)
                if points.shape[1] == 24:
                    edge[:, visible_wall_points:] = np.inf
                return edge
            return distances

        with patch.object(detector, "gate_scores", side_effect=score):
            self.assertIsNone(detector._recover_gate1_cross(10.0, camera, np.eye(3), projection(11)))
            gate = detector._recover_gate1_cross(10.0, camera, np.eye(3), projection(24))
            self.assertIsNotNone(gate)
            np.testing.assert_allclose(gate.center, [8.62, 1.50, 1.0])
            self.assertIsNone(detector._recover_gate1_cross(11.1, camera, np.eye(3), projection(24)))

    def test_gate1_cross_rejects_a_lane_switch_outside_the_near_anchor(self):
        for lane, other_lane in ((1.5, 3.5), (3.5, 1.5)):
            with self.subTest(lane=lane):
                detector = PassageDetector()
                history = detector.gate_approach_observations[0]
                history.extend([(8.8, 8.62, lane), (9.4, 8.68, lane), (9.6, 8.72, lane)])
                camera = np.array([8.41, 2.32 if lane == 1.5 else 2.68, 0.88])
                wrong = PassageDetection("gate", 1, (8.76, other_lane, 1.0), 0.62)
                correct = PassageDetection("gate", 1, (8.74, lane, 1.0), 0.54)

                def detect(gate, stamp, position=camera):
                    return detector._detect_gate_nearby(1, gate, stamp, stamp - 0.2, None,
                                                        np.eye(3), position, np.eye(3), None)

                self.assertIsNone(detector._near_gate_anchor(1, 10.0, camera))
                with patch.object(detector, "_recover_gate1_approach", return_value=None):
                    prior = list(history)
                    self.assertIsNone(detect(wrong, 10.0))
                    self.assertEqual(list(history), prior)
                    self.assertEqual(detect(correct, 10.2), correct)
                    self.assertEqual(detect(wrong, 10.4, camera - [0.7, 0, 0]), wrong)

                history.clear()
                history.extend(prior)
                self.assertEqual(detect(wrong, 11.0), wrong)

    def test_gate2_approach_retry_requires_distinct_recent_images(self):
        detector = PassageDetector()
        frame = np.zeros((16, 16, 3), dtype=np.uint8)
        intrinsics = [385, 0, 8, 0, 385, 8, 0, 0, 1]
        gate1, low_gate2 = [np.zeros(len(centers)) for centers in detector.gate_centers]
        visible_gate2 = low_gate2.copy()
        visible_gate2[len(visible_gate2) // 2] = 0.75

        def detect(stamp, x=10.3, *, retry=True, already_visible=False):
            scores = [gate1, visible_gate2 if already_visible else low_gate2]
            if retry:
                scores.append(visible_gate2)
            with patch.object(detector, "gate_scores", side_effect=scores) as scorer:
                targets = detector.detect(frame, intrinsics, [x, 2.5, 2.0],
                                          [0, 0, 0, 1], [0, 0, -0.1], [0, np.pi / 2, 0],
                                          image_stamp=stamp)
            self.assertEqual(scorer.call_count, len(scores))
            return next((g for g in targets if (g.kind, g.index) == ("gate", 2)), None)

        self.assertIsNone(detect(10.0))
        self.assertIsNone(detect(10.0))
        self.assertIsNone(detect(10.6))
        self.assertEqual(detect(10.8).center, (11.5, 2.5, 1.0))
        self.assertIsNotNone(detect(11.0, retry=False, already_visible=True))
        self.assertIsNone(detect(11.2))
        self.assertIsNone(detect(11.4, x=10.75, retry=False))
        self.assertIsNone(detect(11.6))

    def test_gate2_attitude_retry_checks_current_frame_against_recent_middle_track(self):
        frame = np.full((32, 32, 3), 120, dtype=np.uint8)
        frame[:, 16:] = 230
        intrinsics = [385, 0, 16, 0, 385, 16, 0, 0, 1]
        for track_lane, repeated, gap_blocked, searches, expected in (
                (2.5, False, False, 1, [(11.5, 2.5, 1.0)]),
                (2.5, True, False, 0, []),
                (3.5, False, False, 0, []),
                (2.5, False, True, 3, [])):
            with self.subTest(track_lane=track_lane, repeated=repeated, gap_blocked=gap_blocked):
                detector = PassageDetector()
                detector.gate_approach_observations[1].extend(
                    [(9.6, 11.5, track_lane), (9.8, 11.5, track_lane)])
                detector.last_image_stamp = 10.0 if repeated else 9.8
                gate1, low_gate2 = [np.zeros(len(centers)) for centers in detector.gate_centers]
                corrected = low_gate2.copy()
                corrected[len(corrected) // 2] = 0.75
                scores = [gate1, low_gate2] + [corrected, low_gate2] * searches

                with patch.object(detector, "gate_scores", side_effect=scores) as scorer, \
                        patch.object(detector, "_gate_gap_has_wall", return_value=gap_blocked):
                    targets = detector.detect(frame, intrinsics, [10.75, 2.5, 2.8],
                                              [0, 0, 0, 1], [0, 0, -0.1], [0, np.pi / 2, 0],
                                              image_stamp=10.0)
                self.assertEqual(scorer.call_count, len(scores))
                self.assertEqual([g.center for g in targets if (g.kind, g.index) == ("gate", 2)],
                                 expected)

    def test_gate2_low_approach_matches_height_and_attitude_in_distinct_images(self):
        detector = PassageDetector()
        frame = np.full((32, 32, 3), 120, dtype=np.uint8)
        frame[:, 16:] = 230
        intrinsics = [385, 0, 16, 0, 385, 16, 0, 0, 1]

        def scores(centers, position, _project):
            result = np.zeros(len(centers))
            if len(centers) == len(detector.gate_centers[1]) and 1.185 < position[2] < 1.195:
                result[len(centers) // 2] = 0.75
            return result

        def gate2(stamp, x=10.90, z=1.20):
            targets = detector.detect(frame, intrinsics, [x, 2.5, z], [0, 0, 0, 1],
                                      [0, 0, -0.1], [0, np.pi / 2, 0], image_stamp=stamp)
            return [g.center for g in targets if (g.kind, g.index) == ("gate", 2)]

        with patch.object(detector, "gate_scores", side_effect=scores), \
                patch.object(detector, "_gate_gap_has_wall", return_value=False):
            self.assertEqual(gate2(10.0), [])
            self.assertEqual(gate2(10.2), [(11.5, 2.5, 1.0)])
            self.assertEqual(gate2(10.2), [])
            self.assertEqual(gate2(10.4, z=1.50), [])
            self.assertEqual(gate2(10.6, x=11.20), [])

    def test_gate2_cross_retry_requires_current_evidence_for_the_middle_opening(self):
        detector = PassageDetector()
        frame = np.full((32, 32, 3), 120, dtype=np.uint8)
        frame[:, 16:] = 230
        intrinsics = [385, 0, 16, 0, 385, 16, 0, 0, 1]
        candidates = detector.gate_centers[1] + detector.offset
        center = (11.5, 2.5, 1.0)
        middle = int(np.argmin(np.linalg.norm(candidates - center, axis=1)))
        best = middle

        def scores(centers, position, _project):
            result = np.zeros(len(centers))
            if len(centers) == len(candidates) and 1.23 < position[2] < 1.25:
                result[best] = 0.80
            return result

        def gate2(stamp, image=frame, x=11.12):
            detections = detector.detect(image, intrinsics, [x, 2.5, 1.20], [0, 0, 0, 1],
                                         [0, 0, -0.1], [0, np.pi / 2, 0], image_stamp=stamp)
            return [g.center for g in detections if (g.kind, g.index) == ("gate", 2)]

        with patch.object(detector, "gate_scores", side_effect=scores), \
                patch.object(detector, "_gate_gap_has_wall", return_value=False) as blocked:
            self.assertEqual(gate2(10.0), [])
            self.assertEqual(gate2(10.2), [center])
            self.assertEqual(gate2(10.2), [])
            self.assertEqual(gate2(10.4, np.zeros_like(frame)), [])
            blocked.return_value = True
            self.assertEqual(gate2(10.6), [])
            blocked.return_value = False
            best = middle - 1
            self.assertEqual(gate2(10.8), [])
            best = middle
            self.assertEqual(gate2(11.0), [])
            self.assertEqual(gate2(11.2), [center])
            self.assertEqual(gate2(12.2, x=11.32), [])

    def test_gate2_observation_yaw_retry_requires_two_current_images(self):
        detector = PassageDetector()
        frame = np.full((32, 32, 3), 120, dtype=np.uint8)
        frame[:, 16:] = 230
        intrinsics = [385, 0, 16, 0, 385, 16, 0, 0, 1]
        center = (11.5, 2.5, 1.0)
        candidates = detector.gate_centers[1] + detector.offset
        best = int(np.argmin(np.linalg.norm(candidates - center, axis=1)))
        scores = np.zeros(len(candidates))
        scores[best] = 0.80

        def gate2(stamp, image=frame):
            targets = detector.detect(image, intrinsics, [10.75, 2.5, 2.15], [0, 0, 0, 1],
                                      [0, 0, -0.1], [0, np.pi / 2, 0], image_stamp=stamp)
            return [g.center for g in targets if (g.kind, g.index) == ("gate", 2)]

        with patch.object(detector, "gate_scores", side_effect=lambda centers, *_: np.zeros(len(centers))), \
                patch.object(detector, "_retry_gate2_attitude", return_value=(scores, best, .20)) as retry:
            self.assertEqual(gate2(10.0), [])
            self.assertEqual(gate2(10.2), [center])
            self.assertEqual(gate2(10.2), [])
            self.assertEqual(gate2(10.4, np.zeros_like(frame)), [])
            self.assertEqual(gate2(10.6), [])
            self.assertEqual(retry.call_count, 3)

    def test_gate2_front_limit_refines_only_with_unambiguous_same_lane(self):
        detector = PassageDetector()
        frame = np.zeros((16, 16, 3), dtype=np.uint8)
        intrinsics = [385, 0, 8, 0, 385, 8, 0, 0, 1]
        gate1, gate2 = [np.zeros(len(centers)) for centers in detector.gate_centers]
        front = gate2.copy()
        front[0] = 0.85
        for shifted_index, rival_score, expected_x in (
                (9, 0.0, 11.44), (10, 0.0, 11.38), (0, 0.0, 11.38), (9, 0.67, 11.38)):
            with self.subTest(shifted_index=shifted_index, rival_score=rival_score):
                shifted = gate2.copy()
                shifted[shifted_index] = 0.75
                shifted[11] = rival_score
                with patch.object(detector, "gate_scores", side_effect=[gate1, front, shifted]):
                    targets = detector.detect(frame, intrinsics, [10.0, 3.0, 2.0],
                                              [0, 0, 0, 1], [0, 0, -0.1], [0, np.pi / 2, 0],
                                              image_stamp=10.0)
                gate = next(g for g in targets if (g.kind, g.index) == ("gate", 2))
                self.assertAlmostEqual(gate.center[0], expected_x)
                self.assertEqual(gate.center[1], 3.5)

    def test_middle_gate_uses_distinct_approach_images_and_current_corners(self):
        for index, gate_x in ((1, 9.02), (2, 11.50)):
            with self.subTest(index=index):
                self.check_middle_gate_nearby(index, gate_x)

    def check_middle_gate_nearby(self, index, gate_x):
        detector = PassageDetector()
        matrix = np.array([[385.36, 0.0, 320.5], [0.0, 385.36, 240.5], [0.0, 0.0, 1.0]])
        rpy = [0.0, np.pi / 2, 0.0]
        rotation = rpy_to_matrix(rpy) @ OPTICAL_TO_CAMERA
        position = np.array([gate_x - 0.15, 2.52, 1.20])
        approach = np.array([gate_x - 0.85, 2.52, 2.00])
        estimate_x = gate_x - 0.02

        def wall_image(camera):
            # Draw opposite wall ends with both physical corners inside the image.
            image = np.full((480, 640), 255, dtype=np.uint8)
            for sign, border in ((1, 0), (-1, 639)):
                points = np.array([[gate_x - 0.1, 2.5 + sign * 0.5, 0.0],
                                   [gate_x + 0.1, 2.5 + sign * 0.5, 0.0]])
                projected = (points - camera) @ rotation @ matrix.T
                corners = np.rint(projected[:, :2] / projected[:, 2:]).astype(np.int32)
                outer = [(border, corners[1, 1]), (border, corners[0, 1] - 38)]
                cv2.fillConvexPoly(image, np.vstack([corners, outer]).astype(np.int32), 95)
            return image

        gray = wall_image(position)

        def detect(current_x, stamp, image=gray, camera=position):
            def score(centers, *_, **_options):
                return 0.75 * (np.isclose(centers[:, 0], current_x) & np.isclose(centers[:, 1], 2.5))

            detector.gate_scores = score
            frame = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            detections = detector.detect(frame, matrix, camera, [0, 0, 0, 1],
                                         [0, 0, 0], rpy, image_stamp=stamp)
            return next((d for d in detections if d.kind == "gate" and d.index == index), None)

        detect(estimate_x, 1.0, camera=approach)
        detect(estimate_x, 1.0, camera=approach)
        self.assertIsNone(detect(np.nan, 2.0))
        detect(estimate_x, 3.0, camera=approach)
        competing_x = estimate_x - 0.22 if index == 1 else np.nan
        found = detect(competing_x, 11.0)
        self.assertIsNotNone(found)
        np.testing.assert_allclose(found.center, [gate_x, 2.5, 1.0], atol=0.01)
        self.assertGreaterEqual(found.confidence, 0.52)

        black = np.zeros_like(gray)
        half = gray.copy()
        half[:, :320] = 0
        self.assertIsNone(detect(competing_x, 11.2, black))
        self.assertIsNone(detect(np.nan, 11.4, half))

        departure = position + [0.53, 0.0, 0.0]
        after = detect(np.nan, 13.4, wall_image(departure), departure)
        if index == 2:
            self.assertIsNotNone(after)
            np.testing.assert_allclose(after.center, [gate_x, 2.5, 1.0], atol=0.01)
        else:
            self.assertIsNone(after)
        self.assertIsNone(detect(np.nan, 13.6, black, departure))
        far = departure + [0.16, 0.0, 0.0]
        self.assertIsNone(detect(np.nan, 13.8, wall_image(far), far))
        self.assertIsNone(detect(np.nan, 26.0))
        self.assertIsNone(detect(np.nan, 26.0))
        self.assertIsNone(detect(np.nan, 26.6))
        reacquired = detect(np.nan, 26.8)
        if index == 2:
            self.assertIsNotNone(reacquired)
            np.testing.assert_allclose(reacquired.center, [gate_x, 2.5, 1.0], atol=0.01)
        else:
            self.assertIsNone(reacquired)
        self.assertIsNone(detect(np.nan, 27.0, black))
        self.assertIsNone(detect(np.nan, 27.2))
        self.assertIsNone(detect(np.nan, 0.0))
        self.assertIsNone(detect(np.nan, 11.0))
