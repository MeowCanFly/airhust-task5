#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Replay the gate 2 handoff with the production state machine."""

import argparse
import sys
from pathlib import Path

import rosbag

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))

from mission_state_machine import (  # noqa: E402
    FlightStateSample,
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


REPLAY_TOPICS = (
    "/mavros/local_position/pose",
    "/mavros/state",
    "/mavros/setpoint_raw/target_local",
    "/pointcloud/obstacles",
    "/vision/passage_targets",
    "/vision/recognitions",
)


def message_time(msg, bag_time):
    if hasattr(msg, "header") and msg.header.stamp.to_sec() > 0.0:
        return msg.header.stamp.to_sec()
    return bag_time.to_sec()


def apply_message(machine, topic, msg, received):
    if topic == "/mavros/local_position/pose":
        machine.add_pose(PoseSample(
            stamp=msg.header.stamp.to_sec(),
            received=received,
            frame_id=msg.header.frame_id,
            x=msg.pose.position.x,
            y=msg.pose.position.y,
            z=msg.pose.position.z,
        ))
    elif topic == "/mavros/state":
        machine.add_fcu_state(FlightStateSample(
            received=received,
            connected=msg.connected,
            armed=msg.armed,
            mode=msg.mode,
        ))
    elif topic == "/mavros/setpoint_raw/target_local":
        machine.add_setpoint(SetpointSample(
            stamp=msg.header.stamp.to_sec(),
            received=received,
        ))
    elif topic == "/pointcloud/obstacles":
        machine.add_obstacles(ObstacleBatch(
            stamp=msg.header.stamp.to_sec(),
            received=received,
            frame_id=msg.header.frame_id,
            valid=msg.valid,
        ))
    elif topic == "/vision/passage_targets":
        machine.add_passage_targets(PassageBatch(
            stamp=msg.header.stamp.to_sec(),
            received=received,
            frame_id=msg.header.frame_id,
            targets=[
                PassageItem(
                    kind=target.kind,
                    index=target.index,
                    visible=target.visible,
                    confidence=target.confidence,
                    x=target.pose.position.x,
                    y=target.pose.position.y,
                    z=target.pose.position.z,
                    orientation=(
                        target.pose.orientation.x,
                        target.pose.orientation.y,
                        target.pose.orientation.z,
                        target.pose.orientation.w,
                    ),
                )
                for target in msg.targets
            ],
        ))
    elif topic == "/vision/recognitions":
        machine.add_recognitions(RecognitionBatch(
            stamp=msg.header.stamp.to_sec(),
            received=received,
            frame_id=msg.header.frame_id,
            items=[
                RecognitionItem(
                    label=item.label,
                    stamp=item.header.stamp.to_sec(),
                    frame_id=item.header.frame_id,
                    confidence=item.confidence,
                    x=item.pose.position.x,
                    y=item.pose.position.y,
                    z=item.pose.position.z,
                )
                for item in msg.results
            ],
        ))
    else:
        raise ValueError("Unexpected replay topic: %s" % topic)


def replay(bag_path, start, end, step):
    records = []
    initial = []
    with rosbag.Bag(str(bag_path), "r") as bag:
        for topic, msg, bag_time in bag.read_messages(topics=REPLAY_TOPICS):
            stamp = message_time(msg, bag_time)
            record = (stamp, topic, msg)
            if stamp < start:
                initial.append(record)
            if start <= stamp <= end:
                records.append(record)

    machine = MissionStateMachine(MissionConfig())
    machine.initialized = True
    machine.last_now = start - step
    machine.current_passage_index = 2
    for stamp, topic, msg in initial:
        apply_message(machine, topic, msg, stamp)
    machine._transition(States.GATE_ALIGN, start - step, "replay gate 2 setup")

    transitions = []
    last_state = machine.state
    records.sort(key=lambda record: record[0])
    record_index = 0
    tick_count = int(round((end - start) / step))
    for tick in range(tick_count + 1):
        now = start + tick * step
        while record_index < len(records) and records[record_index][0] <= now:
            stamp, topic, msg = records[record_index]
            apply_message(machine, topic, msg, now)
            record_index += 1

        machine.update(now)
        for request in machine.drain_services():
            machine.complete_service(request.name, True)
        for level, text in machine.drain_logs():
            print("%.3f %s %s" % (now, level, text))
        if machine.state != last_state:
            transitions.append((now, machine.state))
            print("%.3f STATE %s" % (now, machine.state))
            last_state = machine.state
        if machine.state in (States.QR_INSPECT, States.ABORT):
            break

    print("FINAL %.3f %s" % (now, machine.state))
    print("TRANSITIONS %s" % transitions)
    return 0 if machine.state == States.QR_INSPECT else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("--start", type=float, default=21.0)
    parser.add_argument("--end", type=float, default=39.2)
    parser.add_argument("--step", type=float, default=0.05)
    args = parser.parse_args()
    return replay(args.bag, args.start, args.end, args.step)


if __name__ == "__main__":
    sys.exit(main())
