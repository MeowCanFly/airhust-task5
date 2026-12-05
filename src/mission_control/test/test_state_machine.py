#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import ast
import math
import sys
import unittest
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from mission_state_machine import (  # noqa: E402
    FlightStateSample,
    Goal,
    MissionConfig,
    MissionStateMachine,
    ObstacleBatch,
    PassageBatch,
    PassageItem,
    PoseSample,
    RecognitionBatch,
    RecognitionItem,
    SetpointSample,
    States,
)


def recognition(stamp, labels):
    items = []
    for label in labels:
        items.append(RecognitionItem(
            label=label,
            stamp=stamp,
            frame_id="map",
            confidence=0.9,
            x=15.0 if label.startswith("pad:") else 13.0,
            y=2.0 if label.startswith("pad:") else 0.0,
            z=0.0,
        ))
    return RecognitionBatch(
        stamp=stamp, received=stamp, frame_id="map", items=items
    )


def passage(stamp, kind="gate", index=1, visible=True):
    if kind == "gate":
        x = 8.6 if index == 1 else 11.5
        y = -2.5 if index == 1 else -1.5
        z = 1.0
    else:
        x, y, z = 8.8, -4.5, 1.2
    return PassageBatch(
        stamp=stamp,
        received=stamp,
        frame_id="map",
        targets=[PassageItem(
            kind=kind,
            index=index,
            visible=visible,
            confidence=0.9,
            x=x,
            y=y,
            z=z,
            orientation=(0.0, 0.0, 0.0, 1.0),
        )],
    )


def obstacles(stamp, valid=True):
    return ObstacleBatch(
        stamp=stamp, received=stamp, frame_id="map", valid=valid
    )


def common_inputs(machine, stamp, pose=(0.0, 0.0, 1.2),
                  connected=True, armed=True, mode="OFFBOARD"):
    machine.add_fcu_state(FlightStateSample(
        received=stamp, connected=connected, armed=armed, mode=mode
    ))
    machine.add_setpoint(SetpointSample(stamp=stamp, received=stamp))
    machine.add_pose(PoseSample(
        stamp=stamp,
        received=stamp,
        frame_id="map",
        x=pose[0],
        y=pose[1],
        z=pose[2],
    ))


def update(machine, stamp, service_success=True):
    machine.update(stamp)
    for request in machine.drain_services():
        machine.complete_service(request.name, service_success)


def focused_machine(state, passage_mode="gate", qr_category="doubao", initial_pose=None):
    config = MissionConfig(passage_mode=passage_mode)
    machine = MissionStateMachine(config)
    machine.initialized = True
    machine.last_now = 9.9
    machine.qr_category = qr_category
    if initial_pose is not None:
        pose = initial_pose
    elif state == States.QR_INSPECT:
        pose = (13.0, 0.0, 1.2)
    elif state == States.TAKEOFF:
        pose = (0.0, 0.0, 0.0)
    elif state in (States.PAD_SEARCH, States.PAD_APPROACH):
        pose = (15.0, 2.0, 1.2)
    elif state == States.GATE_ALIGN:
        pose = (7.8, -2.5, 1.6)
    elif state == States.GATE_CROSS:
        pose = (7.8, -2.5, 1.6)
    elif state in (States.RING_ALIGN, States.RING_CROSS):
        pose = (8.0, -4.5, 1.2)
    else:
        pose = (0.0, 0.0, 1.2)
    if state == States.PAD_APPROACH:
        machine.pad_target = RecognitionItem(
            label="pad:doubao",
            stamp=10.0,
            frame_id="map",
            confidence=0.9,
            x=15.0,
            y=2.0,
            z=0.0,
        )
    common_inputs(machine, 10.0, pose=pose)
    machine._transition(state, 10.0, "test setup")
    if state == States.GATE_CROSS:
        machine.gate_cross_center = Goal(8.6, -2.5, 1.6)
    elif state == States.RING_CROSS:
        machine.gate_cross_center = Goal(8.8, -4.5, 1.2)
    return machine


class StateMachineTest(unittest.TestCase):
    def test_gate_safe_hold_handoff_requires_bounded_clearance(self):
        cases = (
            ("clear committed pose", (8.95, -2.5, 1.6), True, True, "next"),
            ("still before gate", (8.55, -2.5, 1.6), True, True, "resume"),
            ("too close to plane", (8.75, -2.5, 1.6), True, True, "resume"),
            ("outside lateral window", (8.95, -2.1, 1.6), True, True, "hold"),
            ("outside height window", (8.95, -2.5, 1.3), True, True, "hold"),
            ("vision stream stalled", (8.95, -2.5, 1.6), False, True, "hold"),
            ("offboard lost", (8.95, -2.5, 1.6), True, False, "hold"),
        )
        for name, pose, vision_fresh, offboard, expected in cases:
            with self.subTest(name=name):
                machine = focused_machine(States.GATE_CROSS)
                common_inputs(machine, 10.1, pose=(7.8, -2.5, 1.6))
                machine.add_passage_targets(PassageBatch(
                    stamp=10.1, received=10.1, frame_id="map", targets=[]
                ))
                update(machine, 10.1)
                self.assertEqual(machine.state, States.GATE_CROSS)
                common_inputs(machine, 10.8, pose=(7.8, -2.5, 1.6))
                update(machine, 10.8)
                self.assertEqual(machine.state, States.SAFE_HOLD)
                self.assertEqual(machine.resume_state, States.GATE_CROSS)
                held_goal = machine.goal

                now = 11.2
                common_inputs(
                    machine,
                    now,
                    pose=pose,
                    mode="OFFBOARD" if offboard else "POSCTL",
                )
                if vision_fresh:
                    machine.add_passage_targets(PassageBatch(now, now, "map"))
                update(machine, now)
                if expected == "next":
                    self.assertEqual(machine.state, States.GATE_ALIGN)
                    self.assertEqual(machine.current_passage_index, 2)
                    self.assertEqual(machine.goal, Goal(*pose))
                elif expected == "resume":
                    self.assertEqual(machine.state, States.GATE_CROSS)
                    self.assertEqual(machine.current_passage_index, 1)
                else:
                    self.assertEqual(machine.state, States.SAFE_HOLD)
                    self.assertEqual(machine.current_passage_index, 1)
                    self.assertEqual(machine.goal, held_goal)

    def test_gate2_safe_hold_handoff_requires_bounded_clearance(self):
        cases = (
            ("clear committed pose", (11.8, -1.5, 1.6), True, True, "next"),
            ("still before gate", (11.6, -1.5, 1.6), True, True, "resume"),
            ("too close to plane", (11.7, -1.5, 1.6), True, True, "resume"),
            ("outside lateral window", (11.8, -1.1, 1.6), True, True, "hold"),
            ("outside height window", (11.8, -1.5, 1.3), True, True, "hold"),
            ("vision stream stalled", (11.8, -1.5, 1.6), False, True, "hold"),
            ("offboard lost", (11.8, -1.5, 1.6), True, False, "hold"),
        )
        for name, pose, vision_fresh, offboard, expected in cases:
            with self.subTest(name=name):
                machine = focused_machine(
                    States.GATE_CROSS, initial_pose=(10.7, -1.5, 1.6)
                )
                machine.current_passage_index = 2
                machine.gate_cross_center = Goal(11.5, -1.5, 1.6)
                common_inputs(machine, 10.1, pose=(11.1, -1.5, 1.6))
                machine.add_passage_targets(PassageBatch(
                    stamp=10.1, received=10.1, frame_id="map", targets=[]
                ))
                update(machine, 10.1)
                self.assertEqual(machine.state, States.GATE_CROSS)
                common_inputs(machine, 10.8, pose=(11.1, -1.5, 1.6))
                update(machine, 10.8)
                self.assertEqual(machine.state, States.SAFE_HOLD)
                self.assertEqual(machine.resume_state, States.GATE_CROSS)
                held_goal = machine.goal

                now = 11.1
                common_inputs(
                    machine,
                    now,
                    pose=pose,
                    mode="OFFBOARD" if offboard else "POSCTL",
                )
                if vision_fresh:
                    machine.add_passage_targets(PassageBatch(now, now, "map"))
                update(machine, now)
                if expected == "next":
                    self.assertEqual(machine.state, States.QR_INSPECT)
                    self.assertIsNone(machine.gate_cross_center)
                    self.assertEqual(machine.goal, Goal(13.0, 0.0, 1.2))
                elif expected == "resume":
                    self.assertEqual(machine.state, States.GATE_CROSS)
                    self.assertEqual(machine.current_passage_index, 2)
                else:
                    self.assertEqual(machine.state, States.SAFE_HOLD)
                    self.assertEqual(machine.current_passage_index, 2)
                    self.assertEqual(machine.goal, held_goal)

    def test_exact_state_contract(self):
        self.assertEqual(States.ALL, (
            "INIT", "TAKEOFF", "HOVER_3S", "CROSS_OBSTACLES",
            "GATE_ALIGN", "GATE_CROSS", "RING_ALIGN", "RING_CROSS",
            "RETURN_CORRIDOR", "QR_INSPECT", "PAD_SEARCH",
            "PAD_APPROACH", "LAND", "DONE", "SAFE_HOLD", "ABORT",
        ))
        self.assertEqual(len(States.ALL), 16)
        with self.assertRaises(ValueError):
            MissionStateMachine(MissionConfig(return_corridor_enabled=True))

    def test_nominal_gate_mainline(self):
        machine = MissionStateMachine(MissionConfig(max_position_jump=1000.0))
        now = 0.0
        pose = (0.0, 0.0, 0.0)
        for _ in range(10):
            now = round(now + 0.1, 3)
            common_inputs(machine, now, pose=pose, armed=False, mode="MANUAL")
            update(machine, now)
        self.assertEqual(machine.state, States.INIT)
        self.assertFalse(machine.service_success)

        now = round(now + 0.1, 3)
        common_inputs(machine, now, pose=pose, armed=False, mode="MANUAL")
        update(machine, now)
        self.assertEqual(machine.state, States.INIT)
        self.assertGreaterEqual(now - machine.setpoint_stream_since, 1.0)
        self.assertTrue(machine.service_success.get("set_mode"))
        self.assertNotIn("arming", machine.service_success)

        now += 0.1
        common_inputs(machine, now, pose=pose, armed=False, mode="OFFBOARD")
        update(machine, now)
        self.assertEqual(machine.state, States.TAKEOFF)

        now += 0.1
        common_inputs(machine, now, pose=(0.0, 0.0, 1.2), armed=True)
        update(machine, now)
        self.assertEqual(machine.state, States.HOVER_3S)

        now += 0.1
        common_inputs(machine, now, pose=(0.0, 0.0, 1.2))
        update(machine, now)
        now += 3.0
        common_inputs(machine, now, pose=(0.0, 0.0, 1.2))
        update(machine, now)
        self.assertEqual(machine.state, States.CROSS_OBSTACLES)
        self.assertEqual(machine.goal, Goal(0.5, 0.0, 2.0))

        now += 0.1
        common_inputs(machine, now, pose=(0.5, 0.0, 2.0))
        machine.add_obstacles(obstacles(now))
        update(machine, now)
        self.assertTrue(machine.obstacle_cruise_ready)
        self.assertEqual(machine.goal, Goal(6.5, 0.0, 2.0))

        now += 0.1
        common_inputs(machine, now, pose=(6.5, 0.0, 2.0))
        machine.add_obstacles(obstacles(now))
        update(machine, now)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.current_passage_index, 1)

        for _ in range(3):
            now += 0.1
            common_inputs(machine, now, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(now, index=1))
            update(machine, now)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

        for _ in range(3):
            now += 0.1
            common_inputs(machine, now, pose=(7.8, -2.5, 1.6))
            machine.add_passage_targets(passage(now, index=1))
            update(machine, now)
        self.assertEqual(machine.state, States.GATE_CROSS)

        now += 0.1
        common_inputs(machine, now, pose=(9.4, -2.5, 1.6))
        machine.add_passage_targets(passage(now, index=1))
        update(machine, now)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.current_passage_index, 2)

        now += 0.1
        common_inputs(machine, now, pose=(9.4, -2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=now, received=now, frame_id="map", targets=[]
        ))
        update(machine, now)
        self.assertEqual(machine.goal, Goal(10.48, 2.5, 2.28))

        for _ in range(3):
            now += 0.1
            common_inputs(machine, now, pose=(10.48, 2.5, 2.28))
            machine.add_passage_targets(passage(now, index=2))
            update(machine, now)
        self.assertTrue(machine.gate2_alignment_locked)
        self.assertEqual(machine.goal, Goal(10.7, -1.5, 1.6))

        now += 0.1
        common_inputs(machine, now, pose=(10.7, -1.5, 1.6))
        machine.add_passage_targets(passage(now, index=2))
        update(machine, now)
        self.assertEqual(machine.state, States.GATE_CROSS)

        now += 0.1
        common_inputs(machine, now, pose=(12.3, -1.5, 1.6))
        machine.add_passage_targets(passage(now, index=2))
        update(machine, now)
        self.assertEqual(machine.state, States.QR_INSPECT)

        for _ in range(3):
            now += 0.1
            common_inputs(machine, now, pose=(13.0, 0.0, 1.2))
            machine.add_recognitions(recognition(now, ["qr:doubao"]))
            update(machine, now)
        self.assertEqual(machine.state, States.PAD_SEARCH)
        self.assertEqual(machine.qr_category, "doubao")

        now += 0.1
        common_inputs(machine, now, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(now, ["pad:doubao"]))
        update(machine, now)
        self.assertEqual(machine.state, States.PAD_APPROACH)

        now += 0.1
        common_inputs(machine, now, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(now, ["pad:doubao"]))
        update(machine, now)
        self.assertEqual(machine.state, States.LAND)

        now += 0.1
        common_inputs(machine, now, pose=(15.0, 2.0, 0.0))
        update(machine, now)
        now += 1.1
        common_inputs(machine, now, pose=(15.0, 2.0, 0.0))
        update(machine, now)
        self.assertEqual(machine.state, States.DONE)
        self.assertTrue(machine.service_success.get("land"))

    def test_qr_requires_three_consecutive_cycles(self):
        machine = focused_machine(States.QR_INSPECT)
        sequence = (
            (10.1, ["qr:doubao"]),
            (10.2, ["qr:doubao"]),
            (10.3, []),
            (10.4, ["qr:doubao"]),
            (10.5, ["qr:qianwen"]),
            (10.6, ["qr:doubao"]),
            (10.7, ["qr:doubao"]),
        )
        for stamp, labels in sequence:
            common_inputs(machine, stamp, pose=(13.0, 0.0, 1.2))
            machine.add_recognitions(recognition(stamp, labels))
            update(machine, stamp)
            self.assertEqual(machine.state, States.QR_INSPECT)
        common_inputs(machine, 10.8, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(10.8, ["qr:doubao"]))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.PAD_SEARCH)
        self.assertEqual(machine.qr_category, "doubao")

    def test_qr_duplicate_stamp_is_not_an_extra_cycle(self):
        machine = focused_machine(States.QR_INSPECT)
        for stamp in (10.1, 10.2, 10.3):
            common_inputs(machine, stamp, pose=(13.0, 0.0, 1.2))
            machine.add_recognitions(recognition(10.1, ["qr:doubao"]))
            update(machine, stamp)
        self.assertEqual(machine.state, States.QR_INSPECT)
        self.assertEqual(machine.qr_count, 1)

    def test_recognition_stop_and_safe_hold_recovery(self):
        machine = focused_machine(States.QR_INSPECT)
        common_inputs(machine, 10.1, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(10.1, []))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.QR_INSPECT)

        common_inputs(machine, 10.8, pose=(13.0, 0.0, 1.2))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertEqual(machine.resume_state, States.QR_INSPECT)

        common_inputs(machine, 11.0, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(11.0, []))
        update(machine, 11.0)
        self.assertEqual(machine.state, States.QR_INSPECT)

    def test_safe_hold_recovery_requires_stable_dwell(self):
        """Recovery inputs must stay clear for the dwell before resuming."""
        machine = focused_machine(States.QR_INSPECT)
        machine.config.safe_hold_recovery_dwell = 2.0
        common_inputs(machine, 10.1, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(10.1, []))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.QR_INSPECT)

        common_inputs(machine, 10.8, pose=(13.0, 0.0, 1.2))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        # First clear tick opens the dwell window but must not resume yet.
        common_inputs(machine, 11.0, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(11.0, []))
        update(machine, 11.0)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        # A stale stream inside the dwell window resets the clock.
        common_inputs(machine, 11.7, pose=(13.0, 0.0, 1.2))
        update(machine, 11.7)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        # Stable stream from 11.8 on. 13.0 is only 1.2 s into the dwell (and
        # would already be 2.0 s past the unreset 11.0 window), so holding
        # here proves the stale tick really restarted the debounce.
        for stamp in (11.8, 12.3, 12.8, 13.0, 13.5):
            common_inputs(machine, stamp, pose=(13.0, 0.0, 1.2))
            machine.add_recognitions(recognition(stamp, []))
            update(machine, stamp)
            self.assertEqual(machine.state, States.SAFE_HOLD)

        common_inputs(machine, 14.0, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(14.0, []))
        update(machine, 14.0)
        self.assertEqual(machine.state, States.QR_INSPECT)

    def test_safe_hold_recovery_dwell_zero_keeps_instant_resume(self):
        """dwell 0.0 preserves the legacy single-tick resume."""
        machine = focused_machine(States.QR_INSPECT)
        machine.config.safe_hold_recovery_dwell = 0.0
        common_inputs(machine, 10.1, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(10.1, []))
        update(machine, 10.1)
        common_inputs(machine, 10.8, pose=(13.0, 0.0, 1.2))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        common_inputs(machine, 11.0, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(11.0, []))
        update(machine, 11.0)
        self.assertEqual(machine.state, States.QR_INSPECT)

    def test_gate_clearance_in_hold_requires_dwell(self):
        """The gate-cleared confirmation also waits out the recovery dwell."""
        machine = focused_machine(States.GATE_CROSS)
        machine.config.safe_hold_recovery_dwell = 1.0
        common_inputs(machine, 10.1, pose=(7.8, -2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_CROSS)
        common_inputs(machine, 10.8, pose=(7.8, -2.5, 1.6))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        cleared_pose = (8.95, -2.5, 1.6)
        for stamp in (11.2, 11.6):
            common_inputs(machine, stamp, pose=cleared_pose)
            machine.add_passage_targets(PassageBatch(stamp, stamp, "map"))
            update(machine, stamp)
            self.assertEqual(machine.state, States.SAFE_HOLD)

        common_inputs(machine, 12.3, pose=cleared_pose)
        machine.add_passage_targets(PassageBatch(12.3, 12.3, "map"))
        update(machine, 12.3)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.current_passage_index, 2)

    def test_config_dwell_validation(self):
        """0.0 disables the debounce; negative dwell is rejected."""
        MissionConfig(safe_hold_recovery_dwell=0.0).validate()
        MissionConfig(safe_hold_recovery_dwell=2.0).validate()
        with self.assertRaises(ValueError):
            MissionConfig(safe_hold_recovery_dwell=-0.1).validate()

    def test_invalid_recognition_enters_safe_hold(self):
        machine = focused_machine(States.QR_INSPECT)
        common_inputs(machine, 10.1, pose=(13.0, 0.0, 1.2))
        machine.add_recognitions(recognition(10.1, ["qr:unknown"]))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)

    def test_pad_search_accepts_only_matching_category(self):
        machine = focused_machine(States.PAD_SEARCH)
        common_inputs(machine, 10.1, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(10.1, ["pad:qianwen"]))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.PAD_SEARCH)

        common_inputs(machine, 10.2, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(10.2, ["pad:doubao"]))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.PAD_APPROACH)
        self.assertEqual(machine.goal, Goal(15.0, 2.0, 1.2))

    def test_pad_search_rejects_matching_label_outside_candidate_area(self):
        machine = focused_machine(States.PAD_SEARCH)
        common_inputs(machine, 10.1, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(RecognitionBatch(
            stamp=10.1,
            received=10.1,
            frame_id="map",
            items=[
                RecognitionItem(
                    label="pad:doubao",
                    stamp=10.1,
                    frame_id="map",
                    confidence=0.9,
                    x=13.0,
                    y=0.0,
                    z=0.0,
                )
            ],
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.PAD_SEARCH)
        self.assertIsNone(machine.pad_target)
        self.assertEqual(machine.goal, Goal(15.0, 2.0, 1.2))

    def test_pad_approach_rejects_out_of_area_label_before_landing(self):
        machine = focused_machine(States.PAD_APPROACH)
        original = machine.pad_target
        stamp = 10.1
        machine.add_recognitions(RecognitionBatch(
            stamp=stamp,
            received=stamp,
            frame_id="map",
            items=[
                RecognitionItem(
                    label="pad:doubao",
                    stamp=stamp,
                    frame_id="map",
                    confidence=0.9,
                    x=13.0,
                    y=0.0,
                    z=0.0,
                )
            ],
        ))
        update(machine, stamp)
        self.assertEqual(machine.state, States.PAD_APPROACH)
        self.assertEqual(machine.pad_target, original)
        self.assertNotEqual(machine.goal.x, 13.0)

    def test_pad_search_empty_results_continue_to_next_candidate(self):
        machine = focused_machine(States.PAD_SEARCH)
        common_inputs(machine, 10.1, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(10.1, []))
        update(machine, 10.1)
        common_inputs(machine, 11.2, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(11.2, []))
        update(machine, 11.2)
        self.assertEqual(machine.state, States.PAD_SEARCH)
        self.assertEqual(machine.goal, Goal(15.0, 0.0, 1.2))

    def test_land_requires_fresh_matching_current_recognition(self):
        machine = focused_machine(States.PAD_APPROACH)
        common_inputs(machine, 10.1, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(10.1, ["pad:pangu"]))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.PAD_APPROACH)

        common_inputs(machine, 10.8, pose=(15.0, 2.0, 1.2))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        machine = focused_machine(States.PAD_APPROACH)
        common_inputs(machine, 10.1, pose=(15.0, 2.0, 1.2))
        machine.add_recognitions(recognition(10.1, ["pad:doubao"]))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.LAND)

    def test_gate_cross_continues_from_committed_center_when_target_hides(self):
        machine = focused_machine(States.GATE_CROSS)
        common_inputs(machine, 10.1, pose=(7.8, -2.5, 1.6))
        machine.add_passage_targets(passage(10.1, visible=True))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_CROSS)
        self.assertEqual(machine.goal.x, 9.4)

        common_inputs(machine, 10.2, pose=(7.8, -2.5, 1.6))
        machine.add_passage_targets(passage(10.2, visible=False))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.GATE_CROSS)
        self.assertEqual(machine.goal, Goal(9.4, -2.5, 1.6))

    def test_gate1_untracked_advances_to_observation_point(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(6.5, 0.0, 1.2))
        common_inputs(machine, 10.1, pose=(6.5, 0.0, 1.2))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate1_layout_overrides_observation_point(self):
        machine = MissionStateMachine(MissionConfig())
        machine.current_passage_index = 1
        # Invalid layout input must be rejected and keep the fixed fallback.
        self.assertFalse(machine.set_layout_gate1(None, 1.5))
        self.assertFalse(machine.set_layout_gate1(float("nan"), 1.5))
        self.assertFalse(machine.set_layout_gate1(9.4479, None))
        self.assertIsNone(machine.layout_gate1)
        self.assertEqual(machine._gate_observation_goal(), Goal(8.05, 2.5, 1.6))
        # seed 7 gate plane (map) at x=9.4479 keeps the validated 0.56 m gap.
        self.assertTrue(machine.set_layout_gate1(9.4479, 2.5))
        goal = machine._gate_observation_goal()
        self.assertAlmostEqual(goal.x, 8.8879, places=6)
        self.assertEqual(goal.y, 2.5)
        self.assertEqual(goal.z, 1.6)

    def test_gate1_layout_search_visits_legal_lanes(self):
        machine = MissionStateMachine(MissionConfig())
        machine.current_passage_index = 1
        # seed 42 right-open lane (map y=1.5): first search point is the
        # actual lane, then the remaining two legal lanes at 1 m spacing.
        base_x = 8.6113 - 0.56
        self.assertTrue(machine.set_layout_gate1(8.6113, 1.5))
        expected = (
            (0, Goal(base_x, 1.5, 1.6)),
            (1, Goal(base_x, 2.5, 1.6)),
            (2, Goal(base_x, 3.5, 1.6)),
        )
        for index, goal in expected:
            machine.gate_search_index = index
            self.assertEqual(machine._gate_observation_goal(), goal)

    def test_gate1_layout_flows_into_update_goal(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(6.5, 0.0, 1.2)
        )
        machine.set_layout_gate1(9.4479, 2.5)
        common_inputs(machine, 10.1, pose=(6.5, 0.0, 1.2))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        goal = machine.goal
        self.assertAlmostEqual(goal.x, 8.8879, places=6)
        self.assertEqual(goal.y, 2.5)
        self.assertEqual(goal.z, 1.6)

    def test_gate2_observation_unaffected_by_layout(self):
        machine = MissionStateMachine(MissionConfig())
        machine.current_passage_index = 2
        self.assertTrue(machine.set_layout_gate1(9.4479, 2.5))
        self.assertEqual(
            machine._gate_observation_goal(), Goal(10.48, 2.5, 2.28)
        )

    def test_layout_gate1_from_param_validates_atomic_value(self):
        # A complete valid layout dict maps to an (x, y) tuple.
        self.assertEqual(
            MissionStateMachine.layout_gate1_from_param(
                {
                    "frame_id": "map",
                    "x": 8.6113,
                    "y": 1.5,
                    "run_id": "run-a",
                },
                expected_run_id="run-a",
            ),
            (8.6113, 1.5),
        )
        # Anything incomplete, mistyped, wrong-framed, non-finite, out of
        # bounds or off the legal lanes must be rejected as a whole.
        bad_values = (
            None,
            "8.6113",
            [8.6113, 1.5],
            {"x": 8.6113, "y": 1.5},
            {"frame_id": "world", "x": 8.6113, "y": 1.5},
            {"frame_id": "map", "y": 1.5},
            {"frame_id": "map", "x": 8.6113},
            {"frame_id": "map", "x": float("nan"), "y": 1.5},
            {"frame_id": "map", "x": 8.6113, "y": float("inf")},
            {"frame_id": "map", "x": 4.0, "y": 1.5},
            {"frame_id": "map", "x": 16.0, "y": 1.5},
            {"frame_id": "map", "x": 8.6113, "y": 2.0},
            {
                "frame_id": "map",
                "x": 8.6113,
                "y": 1.5,
                "run_id": "previous-launch",
            },
        )
        for value in bad_values:
            self.assertIsNone(
                MissionStateMachine.layout_gate1_from_param(
                    value, expected_run_id="run-a"
                ),
                msg="should reject %r" % (value,),
            )
        valid = {
            "frame_id": "map",
            "x": 8.6113,
            "y": 1.5,
            "run_id": "run-a",
        }
        self.assertIsNone(
            MissionStateMachine.layout_gate1_from_param(
                valid, expected_run_id=""
            )
        )
        # A stale payload is rejected first, but the exact next-run payload
        # is still accepted. The ROS adapter keeps polling on the stale case.
        self.assertIsNone(
            MissionStateMachine.layout_gate1_from_param(
                dict(valid, run_id="previous-launch"),
                expected_run_id="run-a",
            )
        )
        self.assertEqual(
            MissionStateMachine.layout_gate1_from_param(
                valid, expected_run_id="run-a"
            ),
            (8.6113, 1.5),
        )

    def test_set_layout_gate1_resets_visibility_counters(self):
        machine = MissionStateMachine(MissionConfig())
        # Simulate visible cycles counted at the fixed observation point.
        machine.passage_visible_key = (1, 8.05, 2.5)
        machine.passage_visible_count = 2
        machine.passage_visible_stamp = 12.34
        machine.gate_search_index = 4
        machine.gate_observation_since = 11.0
        # Adopting a layout moves the observation point: the old cycles
        # belong to different geometry and must not be stitched into the
        # new point's confirmation (#11 vision review, condition 5).
        self.assertTrue(machine.set_layout_gate1(9.4479, 2.5))
        self.assertIsNone(machine.passage_visible_key)
        self.assertEqual(machine.passage_visible_count, 0)
        self.assertIsNone(machine.passage_visible_stamp)
        self.assertEqual(machine.gate_search_index, 0)
        self.assertIsNone(machine.gate_observation_since)
        # Invalid layout must not touch the counters.
        machine.passage_visible_key = (1, 8.05, 2.5)
        machine.passage_visible_count = 2
        machine.passage_visible_stamp = 12.34
        self.assertFalse(machine.set_layout_gate1(float("nan"), 2.5))
        self.assertEqual(machine.passage_visible_count, 2)

    def test_layout_gate1_stale_run_waits_then_accepts_current(self):
        stale = {
            "frame_id": "map",
            "x": 8.0,
            "y": 3.5,
            "run_id": "previous-launch",
        }
        current = {
            "frame_id": "map",
            "x": 9.4479,
            "y": 2.5,
            "run_id": "current-launch",
        }
        self.assertEqual(
            MissionStateMachine.layout_gate1_status(
                stale, "current-launch"
            ),
            ("wait", None),
        )
        self.assertEqual(
            MissionStateMachine.layout_gate1_status(
                current, ""
            ),
            ("wait", None),
        )
        self.assertEqual(
            MissionStateMachine.layout_gate1_status(
                dict(current, frame_id="world"),
                "current-launch",
            ),
            ("invalid", None),
        )
        self.assertEqual(
            MissionStateMachine.layout_gate1_status(
                current, "current-launch"
            ),
            ("ready", (9.4479, 2.5)),
        )

    def test_gate1_search_point_advance_resets_visibility_counters(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        common_inputs(machine, 10.1, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        # Two visible cycles counted at search point 1.
        for stamp in (10.2, 10.3):
            common_inputs(machine, stamp, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertEqual(machine.passage_visible_count, 2)
        # Timeout at point 1 advances to point 2; the counted cycles must
        # not survive the switch (#11 vision review, condition 5).
        now = 10.1 + machine.config.gate_observation_search_timeout + 0.1
        common_inputs(machine, now, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=now, received=now, frame_id="map", targets=[]
        ))
        update(machine, now)
        self.assertEqual(machine.gate_search_index, 1)
        self.assertEqual(machine.passage_visible_count, 0)
        self.assertIsNone(machine.passage_visible_key)
        self.assertIsNone(machine.passage_visible_stamp)

    def test_gate1_observation_waits_for_stable_target_at_hold_point(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        common_inputs(machine, 10.1, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

        common_inputs(machine, 10.2, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.2, index=1, visible=True))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.passage_visible_count, 1)

        common_inputs(machine, 10.3, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.3, index=1, visible=False))
        update(machine, 10.3)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.passage_visible_count, 0)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

        for stamp in (10.4, 10.5, 10.6):
            common_inputs(machine, stamp, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

    def test_gate1_observation_search_cycles_through_three_lanes(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        common_inputs(machine, 10.1, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        for stamp, visible in ((10.2, True), (10.3, False)):
            common_inputs(machine, stamp, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(stamp, index=1, visible=visible))
            update(machine, stamp)
            self.assertIsNotNone(machine.gate_observation_since)
        common_inputs(machine, 10.4, pose=(7.7, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.4, received=10.4, frame_id="map", targets=[]
        ))
        update(machine, 10.4)
        self.assertIsNotNone(machine.gate_observation_since)

        now = 10.1 + machine.config.gate_observation_search_timeout + 0.1
        common_inputs(machine, now, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=now, received=now, frame_id="map", targets=[]
        ))
        update(machine, now)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.gate_search_index, 1)
        self.assertEqual(machine.goal, Goal(8.05, 1.5, 1.6))

        now += 0.1
        common_inputs(machine, now, pose=(8.05, 1.5, 1.6))
        machine.add_passage_targets(passage(now, index=1, visible=True))
        update(machine, now)
        for _ in range(2):
            now += 0.1
            common_inputs(machine, now, pose=(8.05, 1.5, 1.6))
            machine.add_passage_targets(passage(now, index=1, visible=True))
            update(machine, now)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

    def test_gate1_observation_search_advances_to_high_altitude_lanes(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 3.5, 1.6))
        machine.gate_search_index = 2
        common_inputs(machine, 10.1, pose=(8.05, 3.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)

        now = 10.1 + machine.config.gate_observation_search_timeout + 0.1
        common_inputs(machine, now, pose=(8.05, 3.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=now, received=now, frame_id="map", targets=[]
        ))
        update(machine, now)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.gate_search_index, 3)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 2.28))

    def test_gate1_observation_search_exhausts_six_points(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 3.5, 2.28))
        machine.gate_search_index = 5
        common_inputs(machine, 10.1, pose=(8.05, 3.5, 2.28))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)

        now = 10.1 + machine.config.gate_observation_search_timeout + 0.1
        common_inputs(machine, now, pose=(8.05, 3.5, 2.28))
        machine.add_passage_targets(PassageBatch(
            stamp=now, received=now, frame_id="map", targets=[]
        ))
        update(machine, now)
        self.assertEqual(machine.state, States.SAFE_HOLD)

    def test_gate1_first_visible_does_not_finish_observation_early(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(7.92, 2.70, 2.02)
        )
        common_inputs(machine, 10.1, pose=(7.92, 2.70, 2.02))
        machine.add_passage_targets(passage(10.1, index=1, visible=True))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

        common_inputs(machine, 10.2, pose=(7.92, 2.70, 2.02))
        machine.add_passage_targets(passage(10.2, index=1, visible=False))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.passage_visible_count, 0)

        for stamp in (10.3, 10.4):
            common_inputs(machine, stamp, pose=(7.92, 2.70, 2.02))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
            self.assertEqual(machine.state, States.GATE_ALIGN)
            self.assertFalse(machine.gate1_alignment_locked)
        common_inputs(machine, 10.5, pose=(7.92, 2.70, 2.02))
        machine.add_passage_targets(passage(10.5, index=1, visible=True))
        update(machine, 10.5)
        self.assertEqual(machine.state, States.GATE_ALIGN)

        common_inputs(machine, 10.6, pose=(7.92, 2.70, 2.02))
        machine.add_passage_targets(passage(10.6, index=1, visible=True))
        update(machine, 10.6)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))
        self.assertFalse(machine.gate1_alignment_locked)

    def test_gate1_stable_sighting_redirects_observation_lane(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(8.20, 1.95, 1.58)
        )
        machine.set_layout_gate1(8.592, 2.5)

        def visible_gate(stamp):
            return PassageBatch(
                stamp=stamp,
                received=stamp,
                frame_id="map",
                targets=[PassageItem(
                    kind="gate",
                    index=1,
                    visible=True,
                    confidence=0.8,
                    x=8.64,
                    y=2.5,
                    z=1.0,
                    orientation=(0.0, 0.0, 0.0, 1.0),
                )],
            )

        for stamp in (10.1, 10.2, 10.3):
            common_inputs(machine, stamp, pose=(8.20, 1.95, 1.58))
            machine.add_passage_targets(visible_gate(stamp))
            update(machine, stamp)

        # Stable sighting redirects only the observation goal. It does not
        # bypass the full-XYZ hold requirement or lock the crossing center.
        self.assertEqual(machine.gate_search_lane_hint, (1, 2.5))
        self.assertEqual(machine.goal, Goal(8.032, 2.5, 1.6))
        self.assertEqual(machine.passage_visible_count, 0)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.state, States.GATE_ALIGN)

        common_inputs(machine, 10.4, pose=(8.20, 1.95, 1.58))
        machine.add_passage_targets(PassageBatch(
            stamp=10.4, received=10.4, frame_id="map", targets=[]
        ))
        update(machine, 10.4)
        self.assertEqual(machine.goal, Goal(8.032, 2.5, 1.6))

        for stamp in (10.5, 10.6, 10.7):
            common_inputs(machine, stamp, pose=(8.032, 2.5, 1.6))
            machine.add_passage_targets(visible_gate(stamp))
            update(machine, stamp)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertIsNone(machine.gate_search_lane_hint)
        self.assertEqual(machine.state, States.GATE_CROSS)
        self.assertEqual(machine.gate_cross_center, Goal(8.64, 2.5, 1.6))

    def test_gate1_visible_cycles_require_distinct_stamps(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        common_inputs(machine, 10.1, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.1, index=1, visible=True))
        update(machine, 10.1)
        common_inputs(machine, 10.2, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.1, index=1, visible=True))
        update(machine, 10.2)
        self.assertEqual(machine.passage_visible_count, 1)
        self.assertNotEqual(machine.goal, Goal(7.8, -2.5, 1.6))

        common_inputs(machine, 10.3, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.3, index=1, visible=True))
        update(machine, 10.3)
        self.assertEqual(machine.passage_visible_count, 2)
        common_inputs(machine, 10.4, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.4, index=1, visible=True))
        update(machine, 10.4)
        self.assertEqual(machine.passage_visible_count, 3)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

    def test_gate1_precise_alignment_stays_locked_after_leaving_observation_point(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        for stamp in (10.1, 10.2, 10.3):
            common_inputs(machine, stamp, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

        for stamp, pose in (
            (10.4, (7.95, 2.0, 1.7)),
            (10.5, (7.76, 1.5, 1.0)),
        ):
            common_inputs(machine, stamp, pose=pose)
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
            self.assertEqual(machine.state, States.GATE_ALIGN)
            self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

    def test_gate1_committed_alignment_continues_after_visual_loss(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(8.05, 2.5, 1.6))
        machine.config.max_position_jump = 10.0
        for stamp in (10.1, 10.2, 10.3):
            common_inputs(machine, stamp, pose=(8.05, 2.5, 1.6))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertTrue(machine.gate1_alignment_locked)

        common_inputs(machine, 10.4, pose=(8.05, 2.5, 1.6))
        machine.add_passage_targets(passage(10.4, index=1, visible=False))
        update(machine, 10.4)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertTrue(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(7.8, -2.5, 1.6))

        common_inputs(machine, 10.8, pose=(7.8, -2.5, 1.6))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.GATE_CROSS)

    def test_gate_align_heights_do_not_change_ring(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(10.7, -1.5, 1.6))
        machine.current_passage_index = 2
        machine.gate2_alignment_locked = True
        machine._transition(States.GATE_ALIGN, 10.0, "test gate 2 setup")
        machine.add_passage_targets(passage(10.1, index=2, visible=True))
        common_inputs(machine, 10.1, pose=(10.7, -1.5, 1.6))
        update(machine, 10.1)
        self.assertEqual(machine.goal, Goal(10.7, -1.5, 1.6))

        ring = focused_machine(
            States.RING_ALIGN, passage_mode="ring", initial_pose=(8.0, -4.5, 1.2)
        )
        ring.add_passage_targets(passage(10.1, kind="ring", visible=True))
        common_inputs(ring, 10.1, pose=(8.0, -4.5, 1.2))
        update(ring, 10.1)
        self.assertEqual(ring.goal, Goal(8.0, -4.5, 1.2))

    def test_gate2_untracked_advances_to_observation_point(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(9.4, 1.5, 1.0))
        machine.current_passage_index = 2
        machine._transition(States.GATE_ALIGN, 10.0, "test gate 2 setup")
        common_inputs(machine, 10.1, pose=(9.4, 1.5, 1.0))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.goal, Goal(10.48, 2.5, 2.28))

    def test_gate2_observation_requires_stable_visibility_before_alignment(self):
        observation = (10.48, 2.5, 2.28)
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=observation
        )
        machine.current_passage_index = 2
        machine._transition(States.GATE_ALIGN, 10.0, "test gate 2 setup")

        common_inputs(machine, 10.1, pose=observation)
        machine.add_passage_targets(passage(10.1, index=2, visible=True))
        update(machine, 10.1)
        self.assertFalse(machine.gate2_alignment_locked)
        self.assertEqual(machine.goal, Goal(*observation))

        common_inputs(machine, 10.2, pose=observation)
        machine.add_passage_targets(passage(10.2, index=2, visible=True))
        update(machine, 10.2)
        self.assertFalse(machine.gate2_alignment_locked)

        common_inputs(machine, 10.3, pose=observation)
        machine.add_passage_targets(passage(10.3, index=2, visible=True))
        update(machine, 10.3)
        self.assertTrue(machine.gate2_alignment_locked)
        self.assertEqual(machine.goal, Goal(10.7, -1.5, 1.6))

    def test_gate2_observation_waits_when_target_is_missing_at_point(self):
        observation = (10.48, 2.5, 2.28)
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=observation
        )
        machine.current_passage_index = 2
        machine._transition(States.GATE_ALIGN, 10.0, "test gate 2 setup")
        common_inputs(machine, 10.1, pose=observation)
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.goal, Goal(*observation))

    def test_gate1_lock_requires_full_xyz_and_stable_visibility(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(7.92, 2.70, 2.02)
        )
        for stamp in (10.1, 10.2, 10.3, 10.4):
            common_inputs(machine, stamp, pose=(7.92, 2.70, 2.02))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate1_x_crossing_alone_cannot_release_observation(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(7.806, 1.905, 2.220)
        )
        for stamp in (10.1, 10.2, 10.3):
            common_inputs(machine, stamp, pose=(7.806, 1.905, 2.220))
            machine.add_passage_targets(passage(stamp, index=1, visible=True))
            update(machine, stamp)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertEqual(machine.passage_visible_count, 3)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate1_x_crossing_with_y_in_tolerance_still_checks_z(self):
        machine = focused_machine(
            States.GATE_ALIGN, initial_pose=(7.90, 2.45, 1.90)
        )
        common_inputs(machine, 10.1, pose=(7.90, 2.45, 1.90))
        machine.add_passage_targets(passage(10.1, index=1, visible=True))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate1_invisible_pose_only_allows_safe_observation_search(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(6.5, 0.0, 1.2))
        common_inputs(machine, 10.1, pose=(6.5, 0.0, 1.2))
        machine.add_passage_targets(passage(10.1, index=1, visible=False))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate1_observation_requires_fresh_passage_stream(self):
        machine = focused_machine(States.GATE_ALIGN, initial_pose=(6.5, 0.0, 1.2))
        common_inputs(machine, 10.1, pose=(6.5, 0.0, 1.2))
        machine.add_passage_targets(PassageBatch(
            stamp=9.0, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertNotEqual(machine.goal, Goal(8.05, 2.5, 1.6))

    def test_gate_cross_stops_on_target_timeout(self):
        machine = focused_machine(States.GATE_CROSS)
        common_inputs(machine, 10.1, pose=(7.8, -2.5, 1.6))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_CROSS)
        common_inputs(machine, 10.8, pose=(7.8, -2.5, 1.6))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)

    def test_gate_cross_window_covers_static_wall_transient(self):
        machine = focused_machine(States.GATE_CROSS)
        common_inputs(machine, 10.1, pose=(8.0, -2.2, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.GATE_CROSS)

        common_inputs(machine, 10.2, pose=(8.0, -2.14, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.2, received=10.2, frame_id="map", targets=[]
        ))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertEqual(machine.resume_state, States.GATE_ALIGN)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertIsNone(machine.gate_cross_center)
        self.assertEqual(machine.gate_search_index, 0)

        # Recovery must not resume the abandoned GATE_CROSS. A fresh valid
        # stream is sufficient to return to GATE_ALIGN, where the normal
        # six-point search can reacquire a gate hidden from the hold position.
        common_inputs(machine, 11.0, pose=(8.0, -2.2, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=11.0, received=11.0, frame_id="map", targets=[]
        ))
        update(machine, 11.0)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertFalse(machine.gate1_alignment_locked)
        self.assertFalse(machine.realign_after_cross)

    def test_ring_cross_continues_from_committed_center_when_target_hides(self):
        machine = focused_machine(States.RING_CROSS, passage_mode="ring")
        common_inputs(machine, 10.1, pose=(8.0, -4.5, 1.2))
        machine.add_passage_targets(passage(10.1, kind="ring", visible=True))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.RING_CROSS)
        common_inputs(machine, 10.2, pose=(8.0, -4.5, 1.2))
        machine.add_passage_targets(passage(10.2, kind="ring", visible=False))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.RING_CROSS)
        self.assertAlmostEqual(machine.goal.x, 9.6)
        self.assertEqual((machine.goal.y, machine.goal.z), (-4.5, 1.2))

    def test_gate2_cross_window_recovery_returns_to_alignment(self):
        machine = focused_machine(
            States.GATE_CROSS, initial_pose=(10.7, -1.5, 1.6)
        )
        machine.current_passage_index = 2
        machine.gate2_alignment_locked = True
        machine.gate_cross_center = Goal(11.5, -1.5, 1.6)
        common_inputs(machine, 10.1, pose=(10.7, -0.9, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=10.1, received=10.1, frame_id="map", targets=[]
        ))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertEqual(machine.resume_state, States.GATE_ALIGN)
        self.assertFalse(machine.gate2_alignment_locked)
        self.assertIsNone(machine.gate_cross_center)

        common_inputs(machine, 11.0, pose=(10.7, -1.5, 1.6))
        machine.add_passage_targets(PassageBatch(
            stamp=11.0, received=11.0, frame_id="map", targets=[]
        ))
        update(machine, 11.0)
        self.assertEqual(machine.state, States.GATE_ALIGN)
        self.assertFalse(machine.gate2_alignment_locked)

    def test_ring_cross_stops_on_target_timeout(self):
        machine = focused_machine(States.RING_CROSS, passage_mode="ring")
        common_inputs(machine, 10.1, pose=(8.0, -4.5, 1.2))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.RING_CROSS)
        common_inputs(machine, 10.8, pose=(8.0, -4.5, 1.2))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertEqual(machine.resume_state, States.RING_CROSS)

    def test_unrecovered_safe_hold_aborts_with_log(self):
        machine = focused_machine(States.GATE_CROSS)
        common_inputs(machine, 10.8, pose=(7.8, -2.5, 1.0))
        update(machine, 10.8)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        common_inputs(machine, 16.0, pose=(7.8, -2.5, 1.0))
        update(machine, 16.0)
        self.assertEqual(machine.state, States.ABORT)
        self.assertTrue(any(
            level == "fatal" and "MISSION ABORT" in text
            for level, text in machine.drain_logs()
        ))

    def test_invalid_and_stopped_obstacles_enter_safe_hold(self):
        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.1)
        machine.add_obstacles(obstacles(10.1, valid=False))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)

        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.7)
        update(machine, 10.7)
        self.assertEqual(machine.state, States.SAFE_HOLD)

    def test_fcu_disconnect_and_map_jump_abort(self):
        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.1, connected=False)
        machine.add_obstacles(obstacles(10.1))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.ABORT)
        self.assertIn("FCU disconnected", machine.abort_reason)

        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.1, pose=(0.0, 0.0, 1.2))
        machine.add_obstacles(obstacles(10.1))
        update(machine, 10.1)
        common_inputs(machine, 10.2, pose=(5.0, 0.0, 1.2))
        machine.add_obstacles(obstacles(10.2))
        update(machine, 10.2)
        self.assertEqual(machine.state, States.ABORT)
        self.assertIn("Map", machine.abort_reason)

    def test_repeated_service_failure_aborts(self):
        machine = focused_machine(States.TAKEOFF)
        for stamp in (10.1, 11.2, 12.3):
            common_inputs(machine, stamp, pose=(0.0, 0.0, 0.0), armed=False)
            update(machine, stamp, service_success=False)
        common_inputs(machine, 13.4, pose=(0.0, 0.0, 0.0), armed=False)
        update(machine, 13.4, service_success=False)
        self.assertEqual(machine.state, States.ABORT)
        self.assertIn("service", machine.abort_reason)

    def test_takeoff_safe_hold_waits_for_offboard_before_resume(self):
        machine = focused_machine(States.TAKEOFF)
        common_inputs(
            machine, 10.1, pose=(0.0, 0.0, 0.0), armed=False, mode="MANUAL"
        )
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        common_inputs(
            machine, 10.2, pose=(0.0, 0.0, 0.0), armed=False, mode="MANUAL"
        )
        update(machine, 10.2)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        common_inputs(
            machine, 10.3, pose=(0.0, 0.0, 0.0), armed=False, mode="OFFBOARD"
        )
        update(machine, 10.3)
        self.assertEqual(machine.state, States.TAKEOFF)

    def test_invalid_pose_does_not_use_wall_time(self):
        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.1)
        machine.add_pose(PoseSample(
            stamp=float("nan"), received=10.1, frame_id="map",
            x=0.0, y=0.0, z=1.2,
        ))
        machine.add_obstacles(obstacles(10.1))
        update(machine, 10.1)
        self.assertEqual(machine.state, States.SAFE_HOLD)

    def test_pose_timeout_enters_safe_hold(self):
        machine = focused_machine(States.CROSS_OBSTACLES)
        common_inputs(machine, 10.1)
        machine.add_obstacles(obstacles(10.1))
        update(machine, 10.1)
        machine.add_fcu_state(FlightStateSample(
            received=10.7, connected=True, armed=True, mode="OFFBOARD"
        ))
        machine.add_setpoint(SetpointSample(stamp=10.7, received=10.7))
        machine.add_obstacles(obstacles(10.7))
        update(machine, 10.7)
        self.assertEqual(machine.state, States.SAFE_HOLD)
        self.assertEqual(machine.resume_state, States.CROSS_OBSTACLES)


class RosBoundaryTest(unittest.TestCase):
    def test_production_publishers_and_forbidden_interfaces(self):
        path = PACKAGE_DIR / "scripts" / "mission_node.py"
        source = path.read_text(encoding="utf-8")
        tree = ast.parse(source)
        publishers = []
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            if not isinstance(node.func, ast.Attribute) or node.func.attr != "Publisher":
                continue
            publishers.append(node)
        self.assertEqual(len(publishers), 2)
        self.assertEqual(
            {node.args[0].value for node in publishers},
            {"/mission/goal", "/mission/state"},
        )
        for node in publishers:
            latch = [kw.value for kw in node.keywords if kw.arg == "latch"]
            self.assertEqual(len(latch), 1)
            self.assertIs(latch[0].value, True)
        self.assertNotIn("/mavros/setpoint_raw/local", source)
        self.assertNotIn("/mission/qr_text", source)
        self.assertNotIn("/gazebo/model_states", source)
        self.assertNotIn("time.time(", source)
        self.assertNotIn("time.monotonic(", source)
        self.assertIn("msg.pose.orientation.w = 1.0", source)

    def test_goals_have_map_frame(self):
        machine = focused_machine(States.QR_INSPECT)
        self.assertEqual(machine.goal.frame_id, "map")
        self.assertTrue(all(math.isfinite(value) for value in (
            machine.goal.x, machine.goal.y, machine.goal.z
        )))


class MockNodeContractTest(unittest.TestCase):
    def setUp(self):
        self.path = PACKAGE_DIR / "scripts" / "mock_mission_input.py"
        self.source = self.path.read_text(encoding="utf-8")
        self.tree = ast.parse(self.source)

    def test_mock_publishers_services_and_node_name(self):
        publishers = set()
        services = set()
        node_names = []
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
                continue
            if node.func.attr == "Publisher" and node.args:
                publishers.add(node.args[0].value)
            if node.func.attr == "Service" and node.args:
                services.add(node.args[0].value)
            if node.func.attr == "init_node" and node.args:
                node_names.append(node.args[0].value)
        self.assertEqual(publishers, {
            "/mavros/state",
            "/mavros/local_position/pose",
            "/mavros/setpoint_raw/target_local",
            "/vision/recognitions",
            "/vision/passage_targets",
            "/pointcloud/obstacles",
        })
        self.assertEqual(services, {
            "/mavros/set_mode", "/mavros/cmd/arming", "/mavros/cmd/land",
        })
        self.assertEqual(node_names, ["mock_mission_input"])

    def test_mock_scenarios_install_and_forbidden_topics(self):
        scenarios = None
        for node in self.tree.body:
            if isinstance(node, ast.Assign) and any(
                    isinstance(target, ast.Name) and target.id == "SCENARIOS"
                    for target in node.targets):
                scenarios = ast.literal_eval(node.value)
        self.assertEqual(scenarios, ("normal", "empty", "stalled", "invalid"))
        self.assertIn("PassageTarget.KIND_GATE", self.source)
        self.assertNotIn('"/mavros/setpoint_raw/local"', self.source)
        self.assertNotIn("/mission/qr_text", self.source)
        self.assertNotIn("/gazebo/model_states", self.source)

        cmake = (PACKAGE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
        for script in (
                "scripts/mission_node.py",
                "scripts/mission_state_machine.py",
                "scripts/mock_mission_input.py"):
            self.assertIn(script, cmake)


if __name__ == "__main__":
    unittest.main(verbosity=2)
