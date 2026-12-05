#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS-independent mission state machine.

All timestamps are ROS time represented as seconds. The ROS adapter is
responsible for message conversion, service calls and the two public publishers.
"""

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


class States(object):
    """The 16 state strings registered in docs/interfaces.md."""

    INIT = "INIT"
    TAKEOFF = "TAKEOFF"
    HOVER_3S = "HOVER_3S"
    CROSS_OBSTACLES = "CROSS_OBSTACLES"
    GATE_ALIGN = "GATE_ALIGN"
    GATE_CROSS = "GATE_CROSS"
    RING_ALIGN = "RING_ALIGN"
    RING_CROSS = "RING_CROSS"
    RETURN_CORRIDOR = "RETURN_CORRIDOR"
    QR_INSPECT = "QR_INSPECT"
    PAD_SEARCH = "PAD_SEARCH"
    PAD_APPROACH = "PAD_APPROACH"
    LAND = "LAND"
    DONE = "DONE"
    SAFE_HOLD = "SAFE_HOLD"
    ABORT = "ABORT"

    ALL = (
        INIT, TAKEOFF, HOVER_3S, CROSS_OBSTACLES,
        GATE_ALIGN, GATE_CROSS, RING_ALIGN, RING_CROSS,
        RETURN_CORRIDOR, QR_INSPECT, PAD_SEARCH, PAD_APPROACH,
        LAND, DONE, SAFE_HOLD, ABORT,
    )


FLIGHT_STATES = frozenset((
    States.TAKEOFF, States.HOVER_3S, States.CROSS_OBSTACLES,
    States.GATE_ALIGN, States.GATE_CROSS, States.RING_ALIGN,
    States.RING_CROSS, States.RETURN_CORRIDOR, States.QR_INSPECT,
    States.PAD_SEARCH, States.PAD_APPROACH, States.LAND,
))
PASSAGE_STATES = frozenset((
    States.GATE_ALIGN, States.GATE_CROSS,
    States.RING_ALIGN, States.RING_CROSS,
))
RECOGNITION_STATES = frozenset((
    States.QR_INSPECT, States.PAD_SEARCH, States.PAD_APPROACH,
))
STATE_HANDLER_NAMES = {
    States.TAKEOFF: "_update_takeoff",
    States.HOVER_3S: "_update_hover",
    States.CROSS_OBSTACLES: "_update_cross_obstacles",
    States.GATE_ALIGN: "_update_passage_align",
    States.GATE_CROSS: "_update_passage_cross",
    States.RING_ALIGN: "_update_passage_align",
    States.RING_CROSS: "_update_passage_cross",
    States.RETURN_CORRIDOR: "_update_return_corridor",
    States.LAND: "_update_land",
}
RECOGNITION_HANDLER_NAMES = {
    States.QR_INSPECT: "_update_qr_inspect",
    States.PAD_SEARCH: "_update_pad_search",
    States.PAD_APPROACH: "_update_pad_approach",
}
CATEGORIES = frozenset(("doubao", "qianwen", "pangu"))
RECOGNITION_LABELS = frozenset(
    prefix + category
    for prefix in ("qr:", "pad:")
    for category in CATEGORIES
)
QR_POSITION = (13.0, 0.0)
PAD_CANDIDATES = ((15.0, 2.0), (15.0, 0.0), (15.0, -2.0))
OBSTACLE_EXIT_X = 6.5
MISSION_HEIGHT = 1.2


@dataclass
class MissionConfig:
    pose_timeout: float = 0.5
    obstacle_timeout: float = 0.5
    passage_timeout: float = 0.6
    recognition_timeout: float = 0.6
    setpoint_min_duration: float = 1.0
    setpoint_max_gap: float = 0.5
    setpoint_timeout: float = 0.5
    fcu_state_timeout: float = 1.0
    fcu_action_timeout: float = 5.0
    service_retry_interval: float = 1.0
    service_max_failures: int = 3
    position_xy_tolerance: float = 0.25
    position_z_tolerance: float = 0.15
    hover_duration: float = 3.0
    passage_align_distance: float = 0.8
    passage_cross_distance: float = 0.8
    passage_cross_lateral_tolerance: float = 0.35
    obstacle_climb_x: float = 0.5
    obstacle_cross_height: float = 2.0
    gate1_observe_x: float = 8.05
    gate1_observe_y: float = 2.5
    gate1_observe_z: float = 1.6
    # Approach distance kept in front of the actual gate plane when the map
    # package publishes the layout (issue #11, 2026-12-05).
    gate1_observe_offset_x: float = 0.56
    gate1_search_z: float = 2.28
    gate1_align_z: float = 1.6
    gate1_visible_cycles: int = 3
    gate2_observe_x: float = 10.48
    gate2_observe_y: float = 2.5
    gate2_observe_z: float = 2.28
    gate2_search_z: float = 1.6
    gate2_align_z: float = 1.6
    gate2_visible_cycles: int = 3
    gate_observation_search_timeout: float = 6.0
    gate_search_lane_offset: float = 1.0
    pad_search_dwell: float = 1.0
    pad_match_tolerance: float = 0.8
    land_ground_z: float = 0.15
    land_stable_duration: float = 1.0
    land_timeout: float = 20.0
    safe_hold_abort_timeout: float = 5.0
    # SAFE_HOLD recovery debounce: every recovery input must stay clear for
    # this many seconds before SAFE_HOLD may resume the previous state.
    # 0.0 keeps the legacy single-tick resume; bringup.launch overrides it to
    # damp the GATE_CROSS<->SAFE_HOLD flicker oscillation observed on seed
    # 2026 (issue #11, 2026-12-05): every re-entry re-anchors the hold at the
    # current drifted pose, so each wasted cycle walks the anchor further.
    safe_hold_recovery_dwell: float = 0.0
    max_position_jump: float = 1.0
    max_position_speed: float = 5.0
    passage_mode: str = "gate"
    return_corridor_enabled: bool = False

    def validate(self):
        for name, value in self.__dict__.items():
            if name in ("passage_mode", "return_corridor_enabled"):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("%s must be numeric" % name)
            if not math.isfinite(float(value)):
                raise ValueError("%s must be finite" % name)
            if name == "safe_hold_recovery_dwell":
                # 0.0 disables the debounce (legacy single-tick resume).
                if value < 0:
                    raise ValueError(
                        "%s must be finite and non-negative" % name)
            elif value <= 0:
                raise ValueError("%s must be finite and positive" % name)
        if self.passage_mode not in ("gate", "ring"):
            raise ValueError("passage_mode must be 'gate' or 'ring'")
        if self.return_corridor_enabled:
            raise ValueError("RETURN_CORRIDOR is reserved and not implemented")


@dataclass
class Goal:
    x: float
    y: float
    z: float
    frame_id: str = "map"


@dataclass
class PoseSample:
    stamp: float
    received: float
    frame_id: str
    x: float
    y: float
    z: float


@dataclass
class FlightStateSample:
    received: float
    connected: bool
    armed: bool
    mode: str


@dataclass
class SetpointSample:
    stamp: float
    received: float


@dataclass
class RecognitionItem:
    label: str
    stamp: float
    frame_id: str
    confidence: float
    x: float
    y: float
    z: float


@dataclass
class RecognitionBatch:
    stamp: float
    received: float
    frame_id: str
    items: List[RecognitionItem] = field(default_factory=list)
    valid: bool = True
    error: str = ""


@dataclass
class PassageItem:
    kind: str
    index: int
    visible: bool
    confidence: float
    x: float
    y: float
    z: float
    orientation: Tuple[float, float, float, float]


@dataclass
class PassageBatch:
    stamp: float
    received: float
    frame_id: str
    targets: List[PassageItem] = field(default_factory=list)
    valid: bool = True
    error: str = ""


@dataclass
class ObstacleBatch:
    stamp: float
    received: float
    frame_id: str
    valid: bool
    error: str = ""


@dataclass
class ServiceRequest:
    name: str
    value: object = None


def _finite(values):
    return all(math.isfinite(float(value)) for value in values)


class MissionStateMachine(object):
    """Mission decisions only; this class deliberately has no ROS imports.

    Start reading at update(). Each tick accepts new inputs, checks safety,
    then runs the handler for the current state. State handlers change goals
    or call transition(); mission_node.py turns those outputs into ROS traffic.
    """

    def __init__(self, config=None):
        self.config = config or MissionConfig()
        self.config.validate()
        self.state = States.INIT
        self.state_since = 0.0
        self.initialized = False
        self.goal = None  # type: Optional[Goal]
        self.state_version = 0
        self.goal_version = 0
        self.last_now = 0.0

        # Latest flight inputs. Callbacks only add data; update() makes decisions.
        self.pose = None  # type: Optional[PoseSample]
        self.pose_input_invalid = False
        self.position_jump_detected = False
        self.fcu = None  # type: Optional[FlightStateSample]
        self.setpoint = None  # type: Optional[SetpointSample]
        self.setpoint_stream_since = None  # type: Optional[float]

        # Latest perception plus queues for data received since the last tick.
        self.latest_obstacles = None  # type: Optional[ObstacleBatch]
        self.latest_passage = None  # type: Optional[PassageBatch]
        self.latest_recognition = None  # type: Optional[RecognitionBatch]
        self.pending_obstacles = []
        self.pending_passages = []
        self.pending_recognitions = []

        # Progress within the normal mission route.
        self.current_passage_index = 1
        self.hover_since = None
        self.obstacle_cruise_ready = False
        self.pad_search_index = 0
        self.pad_search_dwell_since = None
        self.qr_category = None
        self.qr_candidate = None
        self.qr_count = 0
        self.last_qr_stamp = None
        self.pad_target = None  # type: Optional[RecognitionItem]
        self.landed_since = None
        self.passage_visible_key = None
        self.passage_visible_count = 0
        self.passage_visible_stamp = None
        self.gate1_alignment_locked = False
        self.gate2_alignment_locked = False
        self.gate_observation_since = None
        self.gate_search_index = 0
        # After a stable in-flight sighting, retarget the current observation
        # x/z to the corresponding task-book lane. Full-XYZ arrival remains
        # mandatory before precise alignment or crossing.
        self.gate_search_lane_hint = None
        # First-gate plane position in map coordinates, published by the map
        # package via /mission_layout/* (None keeps the fixed fallback).
        self.layout_gate1 = None  # type: Optional[tuple]
        self.gate_cross_center = None  # type: Optional[Goal]
        # Set when SAFE_HOLD was entered because an active crossing left its
        # lateral/height window. A fresh, valid but empty passage stream may
        # resume the normal alignment search even if the gate is not visible
        # from the hold position.
        self.realign_after_cross = False

        # Recovery and MAVROS service bookkeeping.
        self.resume_state = None
        self.hold_since = None
        self.hold_reason = ""
        # Timestamp since which every SAFE_HOLD recovery blocker has been
        # continuously clear; reset whenever any blocker reappears so the
        # recovery dwell only completes on a stable input window.
        self.recovery_ready_since = None
        self.offboard_since = None
        self.arming_since = None
        self.abort_reason = ""

        self.service_pending = set()
        self.service_failures = {}  # type: Dict[str, int]
        self.service_success = {}  # type: Dict[str, bool]
        self.service_next_retry = {}  # type: Dict[str, float]
        self.service_requests = []  # type: List[ServiceRequest]
        self.logs = []

    def add_pose(self, sample):
        if (sample.frame_id != "map" or not _finite((sample.stamp, sample.x, sample.y, sample.z))
                or sample.stamp <= 0):
            self.pose_input_invalid = True
            self.logs.append(("warn", "Rejected invalid map pose"))
            return
        self.pose_input_invalid = False
        previous = self.pose
        if previous is not None:
            dt = sample.stamp - previous.stamp
            if dt < 0:
                self.logs.append(("warn", "Ignored out-of-order map pose"))
                return
            if dt > 0:
                distance = math.sqrt(
                    (sample.x - previous.x) ** 2
                    + (sample.y - previous.y) ** 2
                    + (sample.z - previous.z) ** 2
                )
                allowed = max(
                    self.config.max_position_jump,
                    self.config.max_position_speed * dt,
                )
                if distance > allowed:
                    self.position_jump_detected = True
                    self.logs.append((
                        "error",
                        "Map position jump: %.3f m in %.3f s exceeds %.3f m"
                        % (distance, dt, allowed),
                    ))
        self.pose = sample

    def add_fcu_state(self, sample):
        self.fcu = sample

    def add_setpoint(self, sample):
        if not _finite((sample.stamp, sample.received)) or sample.stamp <= 0:
            self.logs.append(("warn", "Rejected setpoint feedback with invalid stamp"))
            return
        previous = self.setpoint
        if previous is not None and sample.stamp <= previous.stamp:
            return
        if previous is None or sample.received - previous.received > self.config.setpoint_max_gap:
            self.setpoint_stream_since = sample.received
        elif self.setpoint_stream_since is None:
            self.setpoint_stream_since = sample.received
        self.setpoint = sample

    def add_obstacles(self, sample):
        if sample.frame_id != "map" or not _finite((sample.stamp,)) or sample.stamp <= 0:
            sample.valid = False
            sample.error = "invalid obstacle header"
        self.pending_obstacles.append(sample)

    def add_passage_targets(self, sample):
        self._validate_passage(sample)
        self.pending_passages.append(sample)

    def add_recognitions(self, sample):
        self._validate_recognition(sample)
        self.pending_recognitions.append(sample)

    def complete_service(self, name, success):
        self.service_pending.discard(name)
        self.service_success[name] = bool(success)
        if success:
            self.service_failures[name] = 0
            self.logs.append(("info", "MAVROS service %s succeeded" % name))
        else:
            count = self.service_failures.get(name, 0) + 1
            self.service_failures[name] = count
            self.logs.append((
                "error", "MAVROS service %s failed (%d/%d)"
                % (name, count, self.config.service_max_failures),
            ))

    def drain_services(self):
        requests = self.service_requests
        self.service_requests = []
        return requests

    def drain_logs(self):
        logs = self.logs
        self.logs = []
        return logs

    def update(self, now):
        """Run one tick: inputs -> global failures -> safety -> state handler."""
        now = self._begin_tick(now)
        recognitions = self._take_pending_recognitions()
        self._check_global_failures(now)

        # INIT, SAFE_HOLD and ABORT need their own recovery/termination logic.
        if self.state == States.DONE:
            return
        if self.state == States.ABORT:
            self._update_abort(now)
            return
        if self.state == States.INIT:
            self._update_init(now)
            return
        if self.state == States.SAFE_HOLD:
            self._update_safe_hold(now)
            return

        # Every normal state must pass the common flight-safety checks first.
        if not self._flight_precheck(now):
            return
        self._dispatch_active_state(recognitions, now)

    def _begin_tick(self, now):
        now = float(now)
        if not _finite((now,)):
            raise ValueError("ROS time must be finite")
        if not self.initialized:
            self.initialized = True
            self.state_since = now
            self.logs.append(("info", "Mission state machine started in INIT"))
        if now < self.last_now:
            self.logs.append(("error", "ROS time moved backwards"))
            if self.state not in (States.INIT, States.DONE, States.ABORT):
                self._enter_abort("ROS time moved backwards", now)
        self.last_now = now
        self._accept_latest_inputs(now)
        return now

    def _take_pending_recognitions(self):
        batches = self.pending_recognitions
        self.pending_recognitions = []
        return batches

    def _check_global_failures(self, now):
        if self.state in (States.DONE, States.ABORT):
            return
        failed_services = [
            name for name, count in self.service_failures.items()
            if count >= self.config.service_max_failures
        ]
        if failed_services:
            self._enter_abort(
                "Repeated MAVROS service failure: %s"
                % ",".join(sorted(failed_services)), now,
            )
        if self.position_jump_detected:
            self._enter_abort("Map reset or position jump detected", now)

    def _dispatch_active_state(self, recognitions, now):
        # Gate and ring share handlers; passage_mode selects the expected target.
        handler_name = STATE_HANDLER_NAMES.get(self.state)
        if handler_name is not None:
            getattr(self, handler_name)(now)
            return
        handler_name = RECOGNITION_HANDLER_NAMES.get(self.state)
        if handler_name is not None:
            getattr(self, handler_name)(recognitions, now)
            return
        self._enter_abort("No handler for state %s" % self.state, now)

    def _accept_latest_inputs(self, now):
        for sample in self.pending_obstacles:
            self.latest_obstacles = sample
        self.pending_obstacles = []
        for sample in self.pending_passages:
            self.latest_passage = sample
            self._track_passage_visibility(sample, now)
        self.pending_passages = []
        for sample in self.pending_recognitions:
            self.latest_recognition = sample
        # Recognition batches are consumed once per tick so each image cycle counts once.

    def _update_init(self, now):
        """Wait for a healthy FCU/pose/setpoint stream, then request OFFBOARD."""
        if not self._fcu_fresh(now) or not self.fcu.connected:
            self.offboard_since = None
            return
        if (self.pose_input_invalid or not self._pose_fresh(now)
                or not self._setpoint_stream_ready(now)):
            self.offboard_since = None
            return
        if self.fcu.mode == "OFFBOARD":
            self._transition(States.TAKEOFF, now, "FCU, pose and setpoint stream ready")
            return
        if self.offboard_since is None:
            self.offboard_since = now
            self.logs.append(("info", "Requesting OFFBOARD after 1 s setpoint stream"))
        self._request_service("set_mode", "OFFBOARD", now)
        if now - self.offboard_since > self.config.fcu_action_timeout:
            self._enter_abort("OFFBOARD was not confirmed before timeout", now)

    def _flight_precheck(self, now):
        if self.fcu is not None and not self.fcu.connected:
            self._enter_abort("FCU disconnected", now)
            return False
        if not self._fcu_fresh(now):
            self._enter_safe_hold("FCU state timeout", now)
            return False
        if self.pose_input_invalid or not self._pose_fresh(now):
            self._enter_safe_hold("Map pose invalid or timed out", now)
            return False
        if not self._setpoint_alive(now):
            self._enter_safe_hold("Setpoint feedback timed out", now)
            return False
        if self.state not in (States.TAKEOFF, States.LAND) and not self.fcu.armed:
            self._enter_abort("FCU disarmed unexpectedly", now)
            return False
        if self.state != States.LAND and self.fcu.mode != "OFFBOARD":
            self._enter_safe_hold("OFFBOARD mode lost", now)
            return False
        return True

    def _update_takeoff(self, now):
        """Arm and wait until the takeoff goal at H, z=1.2 m is reached."""
        if not self.fcu.armed:
            if self.arming_since is None:
                self.arming_since = now
            self._request_service("arming", True, now)
            if now - self.arming_since > self.config.fcu_action_timeout:
                self._enter_abort("Arming was not confirmed before timeout", now)
            return
        if self._at_goal():
            self._transition(States.HOVER_3S, now, "Takeoff height reached")

    def _update_hover(self, now):
        """Accumulate 3 seconds of in-tolerance hovering before obstacle crossing."""
        if not self._at_goal():
            self.hover_since = None
            return
        if self.hover_since is None:
            self.hover_since = now
        if now - self.hover_since >= self.config.hover_duration:
            self._transition(States.CROSS_OBSTACLES, now, "Stable 3 s hover completed")

    def _update_cross_obstacles(self, now):
        """Climb clear of the 1.5 m pillars, then advance until map x reaches 6.5 m."""
        sample = self.latest_obstacles
        if sample is None:
            if now - self.state_since > self.config.obstacle_timeout:
                self._enter_safe_hold("No obstacle input", now)
            return
        if not sample.valid:
            self._enter_safe_hold("Obstacle input invalid", now)
            return
        if not self._fresh(sample.stamp, now, self.config.obstacle_timeout):
            self._enter_safe_hold("Obstacle input timed out", now)
            return
        if not self.obstacle_cruise_ready:
            self._set_goal(Goal(
                self.config.obstacle_climb_x,
                0.0,
                self.config.obstacle_cross_height,
            ))
            if not self._at_goal():
                return
            self.obstacle_cruise_ready = True
            self.logs.append((
                "info",
                "Obstacle crossing clearance reached at z=%.2f m"
                % self.config.obstacle_cross_height,
            ))
            self._set_goal(
                Goal(OBSTACLE_EXIT_X, 0.0, self.config.obstacle_cross_height),
                force=True,
            )
        if self.pose.x >= OBSTACLE_EXIT_X:
            self.current_passage_index = 1
            if self.config.passage_mode == "gate":
                self._transition(States.GATE_ALIGN, now, "Obstacle region crossed")
            else:
                self._transition(States.RING_ALIGN, now, "Obstacle region crossed")

    def _update_passage_align(self, now):
        """Track the current visible gate/ring and approach its alignment pose."""
        if (self.config.passage_mode == "gate"
                and self._gate_observation_locked()):
            self._update_committed_gate_alignment(now)
            return
        observation_pending = self._gate_observation_pending()
        observation_goal = self._gate_observation_goal()
        visible_cycles = (
            self.config.gate1_visible_cycles
            if self.current_passage_index == 1
            else self.config.gate2_visible_cycles
        )
        observation_search = (
            observation_goal is not None
            and not self._gate_observation_locked()
        )
        target = self._current_passage_target(
            now,
            allow_untracked=observation_search,
            # A stale visible=false pose is never used for precise passage.
            # During the explicit safe search phase it is treated like no
            # target so lateral search can continue from the geometric point.
            allow_unstable=observation_search,
        )
        if target is None:
            if observation_search and self.state == States.GATE_ALIGN:
                self._set_goal(observation_goal)
                if not self._at_goal():
                    return
                if self.gate_observation_since is None:
                    self.gate_observation_since = now
                    self.logs.append((
                        "info",
                        "Gate %d observing from search point %d"
                        % (self.current_passage_index, self.gate_search_index + 1),
                    ))
                if (now - self.gate_observation_since
                        <= self.config.gate_observation_search_timeout):
                    return
                if self.gate_search_index + 1 < 6:
                    self.gate_search_lane_hint = None
                    self.gate_search_index += 1
                    self.gate_observation_since = None
                    # Visible cycles counted at the previous search point
                    # must not be stitched into the next one (issue #11
                    # vision review 2026-12-05, condition 5).
                    self._reset_passage_visibility()
                    self.logs.append((
                        "info",
                        "Gate %d advancing to search point %d"
                        % (self.current_passage_index, self.gate_search_index + 1),
                    ))
                    self._set_goal(self._gate_observation_goal(), force=True)
                    return
                self._enter_safe_hold(
                    "Gate %d observation search exhausted six safe hold points"
                    % self.current_passage_index,
                    now,
                )
            return
        if (self.config.passage_mode == "gate"
                and observation_pending
                and target.visible
                and self.passage_visible_count >= visible_cycles
                and self.gate_search_lane_hint is None):
            lane = self._matching_search_lane(target.y)
            if (lane is not None
                    and abs(self.pose.y - lane)
                    > self.config.position_xy_tolerance):
                self.gate_search_lane_hint = (self.current_passage_index, lane)
                self.gate_observation_since = None
                self._reset_passage_visibility()
                observation_goal = self._gate_observation_goal()
                self.logs.append((
                    "info",
                    "Gate %d stable sighting redirects observation to lane %.2f"
                    % (self.current_passage_index, lane),
                ))
        align_z = target.z
        if observation_goal is not None:
            if observation_pending:
                self._set_goal(observation_goal)
                if not self._at_goal():
                    return
            if (self.config.passage_mode == "gate"
                    and self.current_passage_index == 1):
                align_z = self.config.gate1_align_z
            elif (self.config.passage_mode == "gate"
                    and self.current_passage_index == 2):
                align_z = self.config.gate2_align_z
            if self.passage_visible_count < visible_cycles:
                return
            locked = (
                self.gate1_alignment_locked
                if self.current_passage_index == 1
                else self.gate2_alignment_locked
            )
            if not locked:
                if self.current_passage_index == 1:
                    self.gate1_alignment_locked = True
                else:
                    self.gate2_alignment_locked = True
                self.gate_cross_center = Goal(target.x, target.y, align_z)
                self.gate_search_lane_hint = None
                self.logs.append((
                    "info",
                    "Gate %d center committed from stable observation"
                    % self.current_passage_index,
                ))
        goal = Goal(
            target.x - self.config.passage_align_distance,
            target.y,
            align_z,
        )
        self._set_goal(goal)
        if self._at_goal():
            next_state = (
                States.GATE_CROSS if self.config.passage_mode == "gate"
                else States.RING_CROSS
            )
            self._transition(next_state, now, "Passage alignment reached")

    def _update_committed_gate_alignment(self, now):
        """Move to the gate-front alignment point without requiring near-plane visibility."""
        sample = self.latest_passage
        if sample is None:
            if now - self.state_since > self.config.passage_timeout:
                self._enter_safe_hold("No passage stream during committed alignment", now)
            return
        if not sample.valid:
            self._enter_safe_hold(
                "Invalid passage input during committed alignment: %s"
                % sample.error,
                now,
            )
            return
        if not self._fresh(sample.stamp, now, self.config.passage_timeout):
            self._enter_safe_hold("Passage stream timed out during committed alignment", now)
            return
        center = self.gate_cross_center
        if center is None:
            self._enter_safe_hold("Committed gate alignment has no center", now)
            return
        self._set_goal(Goal(
            center.x - self.config.passage_align_distance,
            center.y,
            center.z,
        ))
        if self._at_goal():
            self._transition(States.GATE_CROSS, now, "Committed gate alignment reached")

    def _update_passage_cross(self, now):
        """Complete one bounded crossing from the aligned, committed center."""
        sample = self.latest_passage
        if sample is None:
            if now - self.state_since > self.config.passage_timeout:
                self._enter_safe_hold("No passage target input during crossing", now)
            return
        if not sample.valid:
            self._enter_safe_hold(
                "Invalid passage input during crossing: %s" % sample.error, now
            )
            return
        if not self._fresh(sample.stamp, now, self.config.passage_timeout):
            self._enter_safe_hold("Passage target timed out during crossing", now)
            return
        center = self.gate_cross_center
        if center is None:
            self._enter_safe_hold("Passage crossing has no committed center", now)
            return
        if (abs(self.pose.y - center.y) > self.config.passage_cross_lateral_tolerance
                or abs(self.pose.z - center.z) > self.config.position_z_tolerance):
            self._retry_passage_alignment(
                "Passage crossing left the committed lateral/height window",
                now,
            )
            return
        goal = Goal(
            center.x + self.config.passage_cross_distance,
            center.y,
            center.z,
        )
        self._set_goal(goal)
        if not self._at_goal():
            return
        if self.config.passage_mode == "ring":
            self._transition(States.QR_INSPECT, now, "Ring crossed")
        else:
            self._finish_gate(now, "Gate %d crossed" % self.current_passage_index)

    def _finish_gate(self, now, reason):
        self.gate_cross_center = None
        if self.current_passage_index == 1:
            self.current_passage_index = 2
            self.gate2_alignment_locked = False
            self._transition(States.GATE_ALIGN, now, reason)
            return
        self._transition(States.QR_INSPECT, now, reason)

    def _retry_passage_alignment(self, reason, now):
        """Leave an unsafe crossing at a hold point, then re-align from scratch.

        A held pose outside the committed crossing window cannot satisfy the
        normal GATE_CROSS recovery blockers, so resuming the old crossing
        would deadlock until ABORT. Discard the committed path, require a
        fresh visible target, and recover into the alignment state instead.
        """
        if self.current_passage_index == 1:
            self.gate1_alignment_locked = False
        else:
            self.gate2_alignment_locked = False
        self.gate_cross_center = None
        self.gate_search_index = 0
        self.gate_observation_since = None
        self.gate_search_lane_hint = None
        self.realign_after_cross = True
        self._reset_passage_visibility()
        self._enter_safe_hold(reason, now)
        if self.state != States.SAFE_HOLD:
            return
        self.resume_state = (
            States.GATE_ALIGN
            if self.config.passage_mode == "gate"
            else States.RING_ALIGN
        )
        self.logs.append((
            "info",
            "SAFE_HOLD recovery will re-align %s/%d"
            % (
                "gate" if self.config.passage_mode == "gate" else "ring",
                self.current_passage_index,
            ),
        ))

    def _gate_cleared_in_hold(self, now):
        """Confirm gate clearance using the center saved at alignment."""
        center = self.gate_cross_center
        if (self.config.passage_mode != "gate"
                or self.resume_state != States.GATE_CROSS
                or self.current_passage_index not in (1, 2)
                or center is None or self.pose is None):
            return False
        passage = self.latest_passage
        return (
            passage is not None and passage.valid
            and self._fresh(passage.stamp, now, self.config.passage_timeout)
            and self.pose.x - center.x >= self.config.position_xy_tolerance
            and abs(self.pose.y - center.y)
            <= self.config.passage_cross_lateral_tolerance
            and abs(self.pose.z - center.z) <= self.config.position_z_tolerance
        )

    @staticmethod
    def layout_gate1_from_param(value, expected_run_id=None):
        """Validate the atomic ``/mission_layout/gate1`` parameter.

        Accepts ``{"frame_id": "map", "x": ..., "y": ..., "run_id": ...}``
        and returns an ``(x, y)`` map-coordinate tuple. A value from another
        roslaunch instance, with a wrong frame, non-finite field, out-of-bounds
        x or off-lane y returns ``None``. The caller must then use the complete
        fixed observation tuple, never a mixed layout
        (issue #11 vision review 2026-12-05, conditions 2/4).
        """
        if not expected_run_id or not isinstance(value, dict):
            return None
        if value.get("frame_id") != "map":
            return None
        if str(value.get("run_id", "")) != str(expected_run_id):
            return None
        try:
            x = float(value["x"])
            y = float(value["y"])
        except (KeyError, TypeError, ValueError):
            return None
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        if not 5.0 <= x <= 15.0:
            return None
        if not any(abs(y - lane) <= 0.1 for lane in (1.5, 2.5, 3.5)):
            return None
        return (x, y)

    @staticmethod
    def layout_gate1_status(value, expected_run_id):
        """Classify one parameter read as wait, invalid or ready.

        A missing/empty current run ID or a payload from another launch means
        the current payload has not arrived yet: the ROS adapter must keep
        polling. Only a current-run payload that fails content validation is
        an ``invalid`` terminal fallback for this launch.
        """
        if not isinstance(value, dict):
            return ("invalid", None)
        if not expected_run_id:
            return ("wait", None)
        if str(value.get("run_id", "")) != str(expected_run_id):
            return ("wait", None)
        parsed = MissionStateMachine.layout_gate1_from_param(
            value, expected_run_id=expected_run_id
        )
        if parsed is None:
            return ("invalid", None)
        return ("ready", parsed)

    def set_layout_gate1(self, x, y):
        """Register the first-gate plane position (map) from the map package.

        Invalid input is ignored and the machine keeps the fixed fallback
        observation point. Returns True when the layout was accepted.
        """
        try:
            x = float(x)
            y = float(y)
        except (TypeError, ValueError):
            return False
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        self.layout_gate1 = (x, y)
        # The observation point moves from the fixed tuple to the layout
        # value: visible cycles counted at the old point belong to different
        # geometry and must not be stitched into the new point's
        # confirmation (issue #11 vision review 2026-12-05, condition 5).
        self._reset_passage_visibility()
        self.gate_search_index = 0
        self.gate_observation_since = None
        self.gate_search_lane_hint = None
        return True

    def _gate_observation_goal(self):
        if self.config.passage_mode != "gate":
            return None
        if self.current_passage_index == 1:
            if self.layout_gate1 is not None:
                # The map package publishes the actual first-gate plane
                # position; keep the validated approach distance instead of
                # the fixed world-frame guess (issue #11, 2026-12-05).
                base = Goal(
                    self.layout_gate1[0] - self.config.gate1_observe_offset_x,
                    self.layout_gate1[1],
                    self.config.gate1_observe_z,
                )
            else:
                base = Goal(
                    self.config.gate1_observe_x,
                    self.config.gate1_observe_y,
                    self.config.gate1_observe_z,
                )
        elif self.current_passage_index == 2:
            base = Goal(
                self.config.gate2_observe_x,
                self.config.gate2_observe_y,
                self.config.gate2_observe_z,
            )
        else:
            return None
        # The task book fixes the three door lanes at 1 m spacing. Start at
        # the calibrated centre lane, then visit the two side lanes. These
        # are geometric search points, never Gazebo/vision truth.
        lane_offsets = (
            0.0,
            -self.config.gate_search_lane_offset,
            self.config.gate_search_lane_offset,
        )
        if self.current_passage_index == 1 and self.layout_gate1 is not None:
            # With a known gate lane, search only the three task-book lanes
            # ordered from the actual one, so fallback points stay legal.
            center = self.config.gate1_observe_y
            lane_step = self.config.gate_search_lane_offset
            legal_lanes = (center - lane_step, center, center + lane_step)
            gate_y = self.layout_gate1[1]
            lanes = [gate_y] + [
                lane for lane in legal_lanes if abs(lane - gate_y) > 1e-9
            ]
            lane_offsets = tuple(lane - gate_y for lane in lanes[:3])
        index = min(max(self.gate_search_index, 0), 5)
        lane_index = index % len(lane_offsets)
        pass_index = index // len(lane_offsets)
        search_z = (
            self.config.gate1_search_z
            if self.current_passage_index == 1
            else self.config.gate2_search_z
        )
        goal = Goal(
            base.x,
            base.y + lane_offsets[lane_index],
            base.z if pass_index == 0 else search_z,
        )
        if (self.gate_search_lane_hint is not None
                and self.gate_search_lane_hint[0] == self.current_passage_index):
            goal = Goal(base.x, self.gate_search_lane_hint[1], goal.z)
        return goal

    def _matching_search_lane(self, target_y):
        """Return the legal observation lane nearest a visible target."""
        center = (
            self.config.gate1_observe_y
            if self.current_passage_index == 1
            else self.config.gate2_observe_y
        )
        step = self.config.gate_search_lane_offset
        lanes = (center - step, center, center + step)
        lane = min(lanes, key=lambda value: abs(value - target_y))
        if abs(lane - target_y) > self.config.passage_cross_lateral_tolerance:
            return None
        return lane

    def _gate_observation_pending(self):
        """Require complete XYZ at the observation point before precise alignment."""
        goal = self._gate_observation_goal()
        if goal is None or self.pose is None:
            return False
        locked = (
            self.gate1_alignment_locked
            if self.current_passage_index == 1
            else self.gate2_alignment_locked
        )
        if locked:
            return False
        horizontal = math.hypot(
            self.pose.x - goal.x,
            self.pose.y - goal.y,
        )
        if horizontal <= self.config.position_xy_tolerance:
            return abs(self.pose.z - goal.z) > self.config.position_z_tolerance
        # Any horizontal miss keeps the observation pending. Crossing the
        # observation x alone must not release precise alignment: the exact
        # alignment point has a different y, and the existing x cutoff let
        # the state machine skip full XYZ arrival (issue #11, 2026-12-04).
        # Once locked, the per-gate alignment flag suppresses this entirely.
        return True

    def _gate_observation_locked(self):
        if self.current_passage_index == 1:
            return self.gate1_alignment_locked
        if self.current_passage_index == 2:
            return self.gate2_alignment_locked
        return False

    def _track_passage_visibility(self, sample, now):
        if not sample.valid or not self._fresh(sample.stamp, now, self.config.passage_timeout):
            self._reset_passage_visibility()
            return
        kind = "gate" if self.config.passage_mode == "gate" else "ring"
        key = (kind, self.current_passage_index)
        matches = [
            target for target in sample.targets
            if target.kind == kind and target.index == self.current_passage_index
            and target.visible
        ]
        if not matches:
            self._reset_passage_visibility()
            return
        if key != self.passage_visible_key:
            self.passage_visible_count = 1
        elif sample.stamp != self.passage_visible_stamp:
            self.passage_visible_count += 1
        self.passage_visible_key = key
        self.passage_visible_stamp = sample.stamp

    def _reset_passage_visibility(self):
        self.passage_visible_key = None
        self.passage_visible_count = 0
        self.passage_visible_stamp = None

    def _current_passage_target(self, now, allow_untracked=False,
                                allow_unstable=False):
        sample = self.latest_passage
        if sample is None:
            if now - self.state_since > self.config.passage_timeout:
                self._enter_safe_hold("No passage target input", now)
            return None
        if not sample.valid:
            self._enter_safe_hold("Invalid passage input: %s" % sample.error, now)
            return None
        if not self._fresh(sample.stamp, now, self.config.passage_timeout):
            self._enter_safe_hold("Passage target timed out", now)
            return None
        kind = "gate" if self.config.passage_mode == "gate" else "ring"
        matches = [
            target for target in sample.targets
            if target.kind == kind and target.index == self.current_passage_index
        ]
        if not matches:
            if allow_untracked:
                return None
            self._enter_safe_hold(
                "Current passage %s/%d is not tracked"
                % (kind, self.current_passage_index), now,
            )
            return None
        target = matches[0]
        if not target.visible:
            if allow_unstable:
                return None
            self._enter_safe_hold(
                "Current passage %s/%d is not visible"
                % (kind, self.current_passage_index), now,
            )
            return None
        return target

    def _update_qr_inspect(self, batches, now):
        """Accept one QR category only after three consecutive fresh image cycles."""
        if not self._recognition_stream_usable(now):
            return
        if not self._at_goal():
            self._reset_qr_sequence()
            return
        for batch in batches:
            if not batch.valid or not self._fresh(
                    batch.stamp, now, self.config.recognition_timeout):
                continue
            if self.last_qr_stamp is not None and batch.stamp <= self.last_qr_stamp:
                continue
            self.last_qr_stamp = batch.stamp
            qr_items = [item for item in batch.items if item.label.startswith("qr:")]
            if len(qr_items) != 1:
                self._reset_qr_sequence(keep_stamp=True)
                continue
            label = qr_items[0].label
            if label == self.qr_candidate:
                self.qr_count += 1
            else:
                self.qr_candidate = label
                self.qr_count = 1
            self.logs.append((
                "info", "QR candidate %s: %d/3 valid cycles" % (label, self.qr_count)
            ))
            if self.qr_count == 3:
                self.qr_category = label.split(":", 1)[1]
                self._transition(
                    States.PAD_SEARCH, now, "QR confirmed as %s" % self.qr_category
                )
                return

    def _update_pad_search(self, batches, now):
        """Visit the three pad candidates until the QR-matching label is seen."""
        if not self._recognition_stream_usable(now):
            return
        expected = "pad:%s" % self.qr_category
        for batch in batches:
            if not batch.valid or not self._fresh(
                    batch.stamp, now, self.config.recognition_timeout):
                continue
            matches = [item for item in batch.items if item.label == expected]
            matches = [item for item in matches if self._pad_item_in_candidate_area(item)]
            if matches:
                self.pad_target = min(
                    matches,
                    key=lambda item: math.hypot(
                        item.x - self.goal.x,
                        item.y - self.goal.y,
                    ),
                )
                self._transition(States.PAD_APPROACH, now, "Matching pad observed")
                return
        if self._at_goal():
            if self.pad_search_dwell_since is None:
                self.pad_search_dwell_since = now
            if now - self.pad_search_dwell_since >= self.config.pad_search_dwell:
                self.pad_search_index = (self.pad_search_index + 1) % len(PAD_CANDIDATES)
                self.pad_search_dwell_since = None
                self.logs.append((
                    "info", "PAD_SEARCH moving to candidate %d" % (self.pad_search_index + 1)
                ))
                self._set_goal(self._pad_search_goal(), force=True)
        else:
            self.pad_search_dwell_since = None

    def _update_pad_approach(self, batches, now):
        """Approach the matching pad and require a fresh match before LAND."""
        if not self._recognition_stream_usable(now):
            return
        expected = "pad:%s" % self.qr_category
        for batch in batches:
            if not batch.valid or not self._fresh(
                    batch.stamp, now, self.config.recognition_timeout):
                continue
            matches = [item for item in batch.items if item.label == expected]
            matches = [item for item in matches if self._pad_item_in_candidate_area(item)]
            if matches:
                self.pad_target = matches[0]
                self._set_goal(Goal(
                    self.pad_target.x, self.pad_target.y, MISSION_HEIGHT
                ))
        if self.pad_target is None or not self._fresh(
                self.pad_target.stamp, now, self.config.recognition_timeout):
            self._enter_safe_hold("Matching pad estimate is stale", now)
            return
        latest = self.latest_recognition
        latest_match = (
            latest is not None and latest.valid
            and self._fresh(latest.stamp, now, self.config.recognition_timeout)
            and any(
                item.label == expected and self._pad_item_in_candidate_area(item)
                for item in latest.items
            )
        )
        if latest_match and self._at_goal():
            self._transition(States.LAND, now, "Matching fresh pad confirmed above target")

    def _pad_item_in_candidate_area(self, item):
        return any(
            math.hypot(item.x - x, item.y - y)
            <= self.config.pad_match_tolerance
            for x, y in PAD_CANDIDATES
        )

    def _update_land(self, now):
        """Call the land service and enter DONE after a stable ground height."""
        if not self.service_success.get("land", False):
            self._request_service("land", None, now)
        if self.pose.z <= self.config.land_ground_z:
            if self.landed_since is None:
                self.landed_since = now
            if now - self.landed_since >= self.config.land_stable_duration:
                self._transition(States.DONE, now, "Landing completed")
        else:
            self.landed_since = None
        if (now - self.state_since > self.config.land_timeout
                and self.state == States.LAND):
            self._enter_abort("Landing did not complete before timeout", now)

    def _update_return_corridor(self, now):
        self._enter_abort("RETURN_CORRIDOR is reserved and disabled", now)

    def _update_safe_hold(self, now):
        """Hold position; resume only when all inputs for the old state recover."""
        if self.fcu is not None and not self.fcu.connected:
            self._enter_abort("FCU disconnected during SAFE_HOLD", now)
            return
        if now - self.hold_since > self.config.safe_hold_abort_timeout:
            self._enter_abort("SAFE_HOLD did not recover: %s" % self.hold_reason, now)
            return
        if (self.resume_state != States.LAND and self._fcu_fresh(now)
                and self.fcu.connected and self.fcu.mode != "OFFBOARD"
                and self._setpoint_alive(now)):
            self._request_service("set_mode", "OFFBOARD", now)
        gate_cleared = self._gate_cleared_in_hold(now)
        blockers = self._recovery_blockers(now, gate_cleared)
        if blockers:
            self.recovery_ready_since = None
            return
        if self.recovery_ready_since is None:
            self.recovery_ready_since = now
        if (now - self.recovery_ready_since
                < self.config.safe_hold_recovery_dwell):
            # Debounce: hold the anchor until the recovery inputs stay clear
            # for safe_hold_recovery_dwell seconds.
            return
        if gate_cleared:
            self._finish_gate(
                now,
                "Gate %d clearance confirmed in SAFE_HOLD"
                % self.current_passage_index,
            )
            return
        resume = self.resume_state
        self.logs.append(("info", "SAFE_HOLD recovered; returning to %s" % resume))
        self._transition(resume, now, "Inputs recovered")

    def _recovery_blockers(self, now, gate_cleared=False):
        blockers = []
        if not self._fcu_fresh(now) or not self.fcu.connected:
            blockers.append("FCU state")
        if self.pose_input_invalid or not self._pose_fresh(now):
            blockers.append("map pose")
        if not self._setpoint_alive(now):
            blockers.append("setpoint feedback")
        if self.resume_state not in (States.TAKEOFF, States.LAND):
            if self.fcu is None or not self.fcu.armed:
                blockers.append("armed state")
        if self.resume_state != States.LAND:
            if self.fcu is None or self.fcu.mode != "OFFBOARD":
                blockers.append("OFFBOARD")
        if self.resume_state == States.CROSS_OBSTACLES:
            sample = self.latest_obstacles
            if (sample is None or not sample.valid or not self._fresh(
                    sample.stamp, now, self.config.obstacle_timeout)):
                blockers.append("valid obstacles")
        if self.resume_state in PASSAGE_STATES and not gate_cleared:
            sample = self.latest_passage
            kind = "gate" if self.config.passage_mode == "gate" else "ring"
            stream_usable = (
                sample is not None and sample.valid
                and self._fresh(sample.stamp, now, self.config.passage_timeout)
            )
            if self.resume_state in (States.GATE_CROSS, States.RING_CROSS):
                center = self.gate_cross_center
                if not stream_usable:
                    blockers.append("fresh passage stream")
                if (center is None
                        or abs(self.pose.y - center.y)
                        > self.config.passage_cross_lateral_tolerance
                        or abs(self.pose.z - center.z)
                        > self.config.position_z_tolerance):
                    blockers.append("committed crossing alignment")
            elif (self.resume_state == States.GATE_ALIGN
                  and self._gate_observation_locked()):
                if not stream_usable:
                    blockers.append("fresh passage stream")
                if self.gate_cross_center is None:
                    blockers.append("committed gate center")
            else:
                if not stream_usable:
                    blockers.append("fresh passage stream")
                elif not self.realign_after_cross:
                    valid_target = any(
                        target.kind == kind
                        and target.index == self.current_passage_index
                        and target.visible
                        for target in sample.targets
                    )
                    if not valid_target:
                        blockers.append("fresh visible passage target")
                    if (self.resume_state == States.GATE_ALIGN
                            and self.current_passage_index == 1
                            and self.passage_visible_count
                            < self.config.gate1_visible_cycles):
                        blockers.append("stable gate/1 visibility")
        if self.resume_state in RECOGNITION_STATES:
            sample = self.latest_recognition
            if (sample is None or not sample.valid or not self._fresh(
                    sample.stamp, now, self.config.recognition_timeout)):
                blockers.append("recognition stream")
        if self.resume_state == States.PAD_APPROACH:
            expected = "pad:%s" % self.qr_category
            sample = self.latest_recognition
            if (self.pad_target is None or sample is None
                or not self._fresh(
                    self.pad_target.stamp, now, self.config.recognition_timeout)
                or not any(item.label == expected for item in sample.items)):
                blockers.append("fresh matching pad")
        return blockers

    def _update_abort(self, now):
        """Keep the terminal abort state and request landing when still possible."""
        if (self.fcu is not None and self.fcu.connected and self.fcu.armed
                and not self.service_success.get("land", False)):
            self._request_service("land", None, now)

    def _recognition_stream_usable(self, now):
        sample = self.latest_recognition
        if sample is None:
            if now - self.state_since > self.config.recognition_timeout:
                self._enter_safe_hold("No recognition input", now)
            return False
        if not sample.valid:
            self._enter_safe_hold("Invalid recognition input: %s" % sample.error, now)
            return False
        if not self._fresh(sample.stamp, now, self.config.recognition_timeout):
            self._enter_safe_hold("Recognition input timed out", now)
            return False
        return True

    def _validate_recognition(self, sample):
        if sample.frame_id != "map" or not _finite((sample.stamp,)) or sample.stamp <= 0:
            sample.valid = False
            sample.error = "invalid recognition array header"
            return
        labels = set()
        for item in sample.items:
            if item.label in labels:
                sample.valid = False
                sample.error = "duplicate recognition label"
                return
            labels.add(item.label)
            if (item.label not in RECOGNITION_LABELS or item.frame_id != "map"
                    or item.stamp != sample.stamp
                    or not _finite((item.confidence, item.x, item.y, item.z))
                    or not 0.0 <= item.confidence <= 1.0):
                sample.valid = False
                sample.error = "invalid recognition item"
                return

    def _validate_passage(self, sample):
        if sample.frame_id != "map" or not _finite((sample.stamp,)) or sample.stamp <= 0:
            sample.valid = False
            sample.error = "invalid passage array header"
            return
        ids = set()
        for target in sample.targets:
            key = (target.kind, target.index)
            valid_id = (
                (target.kind == "gate" and target.index in (1, 2))
                or (target.kind == "ring" and target.index == 1)
            )
            if key in ids or not valid_id:
                sample.valid = False
                sample.error = "invalid or duplicate passage ID"
                return
            ids.add(key)
            if (not _finite((target.confidence, target.x, target.y, target.z)
                            + tuple(target.orientation))
                    or not 0.0 <= target.confidence <= 1.0
                    or target.z <= 0
                    or sum(value * value for value in target.orientation) <= 0):
                sample.valid = False
                sample.error = "invalid passage target"
                return

    def _transition(self, new_state, now, reason):
        """The single entry point for changing state and its initial goal."""
        if new_state not in States.ALL:
            raise ValueError("Unregistered mission state: %s" % new_state)
        if new_state != States.GATE_ALIGN:
            self.gate_observation_since = None
        old_state = self.state
        if not (old_state == States.SAFE_HOLD and new_state == States.GATE_ALIGN):
            self._reset_passage_visibility()
        if (new_state == States.GATE_ALIGN
                and old_state in (States.CROSS_OBSTACLES, States.GATE_CROSS)):
            self.gate_search_index = 0
            self.gate_observation_since = None
            self.gate_search_lane_hint = None
        if new_state == States.SAFE_HOLD:
            self.resume_state = old_state
            self.hold_since = now
            self.hold_reason = reason
            self.recovery_ready_since = None
        self.state = new_state
        self.state_since = now
        if new_state != States.SAFE_HOLD:
            self.realign_after_cross = False
        self.state_version += 1
        self.logs.append(("info", "%s -> %s: %s" % (old_state, new_state, reason)))

        if new_state == States.TAKEOFF:
            self.arming_since = None
            self._set_goal(Goal(0.0, 0.0, MISSION_HEIGHT), force=True)
        elif new_state == States.HOVER_3S:
            self.hover_since = None
            self._set_goal(Goal(0.0, 0.0, MISSION_HEIGHT), force=True)
        elif new_state == States.CROSS_OBSTACLES:
            self.obstacle_cruise_ready = False
            self._set_goal(Goal(
                self.config.obstacle_climb_x,
                0.0,
                self.config.obstacle_cross_height,
            ), force=True)
        elif new_state in PASSAGE_STATES:
            self._hold_position(force=True)
        elif new_state == States.QR_INSPECT:
            self._reset_qr_sequence()
            self._set_goal(Goal(QR_POSITION[0], QR_POSITION[1], MISSION_HEIGHT), force=True)
        elif new_state == States.PAD_SEARCH:
            if self.qr_category not in CATEGORIES:
                self._enter_abort("PAD_SEARCH entered without a valid QR category", now)
                return
            self.pad_search_index = 0
            self.pad_search_dwell_since = None
            self._set_goal(self._pad_search_goal(), force=True)
        elif new_state == States.PAD_APPROACH:
            if self.pad_target is None:
                self._enter_abort("PAD_APPROACH entered without a pad target", now)
                return
            self._set_goal(Goal(
                self.pad_target.x, self.pad_target.y, MISSION_HEIGHT
            ), force=True)
        elif new_state == States.LAND:
            self.landed_since = None
            self._hold_position(force=True)
            self._request_service("land", None, now)
        elif new_state in (States.SAFE_HOLD, States.ABORT, States.DONE):
            self._hold_position(force=True)
        if new_state == States.ABORT:
            self.abort_reason = reason
            self.logs.append(("fatal", "MISSION ABORT: %s" % reason))
            if self.pose is not None and self.pose.z > self.config.land_ground_z:
                self.service_success["land"] = False
            if self.fcu is None or not self.fcu.connected:
                self.logs.append(("error", "ABORT cannot call land: FCU unavailable"))
            elif not self.fcu.armed:
                self.logs.append(("info", "ABORT: FCU is already disarmed"))
            self._update_abort(now)

    def _enter_safe_hold(self, reason, now):
        if self.state in (States.SAFE_HOLD, States.ABORT, States.DONE):
            return
        self.logs.append(("warn", "SAFE_HOLD: %s" % reason))
        self._transition(States.SAFE_HOLD, now, reason)

    def _enter_abort(self, reason, now):
        if self.state in (States.ABORT, States.DONE):
            return
        self._transition(States.ABORT, now, reason)

    def _set_goal(self, goal, force=False):
        changed = (
            self.goal is None
            or (goal.x, goal.y, goal.z, goal.frame_id)
            != (self.goal.x, self.goal.y, self.goal.z, self.goal.frame_id)
        )
        self.goal = goal
        if force or changed:
            self.goal_version += 1

    def _hold_position(self, force=False):
        if self.pose is not None:
            self._set_goal(Goal(self.pose.x, self.pose.y, self.pose.z), force=force)
        elif self.goal is not None:
            self._set_goal(self.goal, force=True)
        else:
            self._set_goal(Goal(0.0, 0.0, MISSION_HEIGHT), force=force)

    def _pad_search_goal(self):
        x, y = PAD_CANDIDATES[self.pad_search_index]
        return Goal(x, y, MISSION_HEIGHT)

    def _at_goal(self):
        if self.pose is None or self.goal is None:
            return False
        horizontal = math.hypot(
            self.pose.x - self.goal.x, self.pose.y - self.goal.y
        )
        return (
            horizontal <= self.config.position_xy_tolerance
            and abs(self.pose.z - self.goal.z) <= self.config.position_z_tolerance
        )

    def _reset_qr_sequence(self, keep_stamp=False):
        self.qr_candidate = None
        self.qr_count = 0
        if not keep_stamp:
            self.last_qr_stamp = None

    def _request_service(self, name, value, now):
        if name in self.service_pending:
            return
        if now < self.service_next_retry.get(name, float("-inf")):
            return
        self.service_pending.add(name)
        self.service_next_retry[name] = now + self.config.service_retry_interval
        self.service_requests.append(ServiceRequest(name, value))

    def _fresh(self, stamp, now, timeout):
        age = now - stamp
        return 0.0 <= age <= timeout

    def _pose_fresh(self, now):
        return self.pose is not None and self._fresh(
            self.pose.stamp, now, self.config.pose_timeout
        )

    def _fcu_fresh(self, now):
        return self.fcu is not None and 0.0 <= now - self.fcu.received <= self.config.fcu_state_timeout

    def _setpoint_alive(self, now):
        return (
            self.setpoint is not None
            and 0.0 <= now - self.setpoint.received <= self.config.setpoint_timeout
            and self._fresh(self.setpoint.stamp, now, self.config.setpoint_timeout)
        )

    def _setpoint_stream_ready(self, now):
        return (
            self._setpoint_alive(now)
            and self.setpoint_stream_since is not None
            and now - self.setpoint_stream_since >= self.config.setpoint_min_duration
        )
