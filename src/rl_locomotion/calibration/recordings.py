"""Align D1 Max joint echoes, feedback and motion IDs for offline analysis."""

from collections.abc import Collection, Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from ..simulation.actuators import D1MaxActuators

ECHO = "/joint_shm_controller/joint_cmd_echo"
STATE = "/joint_shm_controller/joint_states"
ODOM = "/odom/mc_odom"
SLAM = "/kiss_slam/odometry"
MOTION = "/robot_control_server/mc_state"
MOTION_TYPE = "robot_common_interface/msg/ControlServerMcState"
MOTIONS = {13: "sport", 5: "crawl", 8: "knee_same"}
MAX_INTERVAL_NS = 7_500_000  # 1.5 periods at the recorded 200 Hz.
GUARD_S = 0.25


@dataclass
class Recording:
    """Joint streams paired by exact header timestamps, in hardware coordinates.

    Attributes:
        stamps: Shared joint header times in nanoseconds, shape (N,).
        time: Feedback receive times in seconds since the first matched feedback.
        cmd: Echo position, velocity and effort, shape (N, 3, 16) in YAML order.
        state: Corresponding feedback, same shape as cmd.
        motion: Leg profile per sample, empty for unsupported or changing motion.
        wheel: Wheel gain label per echo, empty for ambiguous zero commands.
        unmatched: Number of individual messages without a matching header.
        has_motion: Whether motion IDs were recorded instead of assuming sport.
    """

    stamps: np.ndarray
    time: np.ndarray
    cmd: np.ndarray
    state: np.ndarray
    motion: np.ndarray
    wheel: np.ndarray
    unmatched: int
    has_motion: bool

    @property
    def usable(self) -> np.ndarray:
        """Return the mask of samples with two unambiguous gain labels."""
        return (self.motion != "") & (self.wheel != "")

    @property
    def pairs(self) -> np.ndarray:
        """Return feedback indices with a usable, adjacent previous command."""
        valid = self.usable
        ok = valid[1:] & valid[:-1] & (self.motion[1:] == self.motion[:-1])
        return np.flatnonzero(ok & (np.diff(self.stamps) <= MAX_INTERVAL_NS)) + 1


def bag_messages(bag: Path, topics: Collection[str]) -> Iterator[tuple[str, int, object]]:
    """Yield selected ROS messages with their topic and bag receive time in ns.

    Register the firmware-specific MC schema only for bags that include it.
    An absent MC channel supports legacy recordings. An empty one is invalid.
    """
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(bag) as reader:
        selected = [c for c in reader.connections if c.topic in topics]
        # An empty connection filter would make the reader return every topic.
        if not selected:
            return
        has_motion = any(c.topic == MOTION for c in selected)
        if has_motion:
            definition = bag.parent / "ControlServerMcState.txt"
            if not definition.is_file():
                raise ValueError(f"Missing recorded MC message definition: {definition}")
            store.register(get_types_from_msg(definition.read_text(encoding="utf-8"), MOTION_TYPE))
        seen_motion = False
        for conn, timestamp, raw in reader.messages(connections=selected):
            if conn.topic == MOTION:
                seen_motion = True
            yield conn.topic, timestamp, store.deserialize_cdr(raw, conn.msgtype)
        if has_motion and not seen_motion:
            raise ValueError(f"Empty motion state stream in {bag}.")


def joint_values(msg, names: tuple[str, ...], *, effort: bool) -> np.ndarray:
    """Validate and reorder one joint sample, including effort only for torque replay."""
    if len(msg.name) != len(names) or set(msg.name) != set(names):
        raise ValueError(f"Unexpected joint names at {msg.header.stamp}.")
    fields = [msg.position, msg.velocity]
    if effort:
        fields.append(msg.effort)
    values = np.asarray(fields)
    if values.shape != (len(fields), len(names)) or not np.isfinite(values).all():
        raise ValueError(f"Invalid joint data at {msg.header.stamp}.")
    return values[:, [msg.name.index(name) for name in names]]


def motion_labels(received: np.ndarray, events: list[tuple[int, int]]) -> np.ndarray:
    """Align motion IDs by bag receive time, avoiding the undocumented MC clock.

    Both inputs use nanoseconds. Reject stale labels and leave a guard on
    either side of every transition, including transitions via unknown IDs.
    """
    times, ids = np.asarray(sorted(events), dtype=np.int64).T
    index = np.searchsorted(times, received, side="right") - 1
    # A short leading prefix may precede the first 50 Hz MC sample.
    index = np.maximum(index, 0)
    labels = np.array([MOTIONS.get(key, "") for key in ids])[index]
    labels[np.abs(received - times[index]) > 100_000_000] = ""
    for edge in times[1:][np.diff(ids) != 0]:
        labels[np.abs(received - edge) <= GUARD_S * 1e9] = ""
    return labels


def wheel_labels(drives: D1MaxActuators, cmd: np.ndarray) -> np.ndarray:
    """Classify echoes by feedforward ratio without guessing at zero speed."""
    velocity = cmd[:, 1, drives.wheels]
    ff = cmd[:, 2, drives.wheels]
    matches = np.column_stack(
        [
            np.max(np.abs(velocity * gains["ff_per_rad_s"] - ff), axis=1) < 1e-6
            for gains in drives.wheel_modes.values()
        ]
    )
    counts = matches.sum(axis=1)
    if np.any(counts == 0):
        raise ValueError("Unexpected wheel feedforward ratio in the command echo.")
    labels = np.array(list(drives.wheel_modes))[matches.argmax(axis=1)]
    labels[counts > 1] = ""
    return labels


def read_recording(bag: Path, drives: D1MaxActuators) -> Recording:
    """Read joint data and optional motion IDs, preserving raw values and gaps.

    The recorder saves the firmware-specific MC definition next to bag/.
    Joint-only recordings retain the original sport profile for legacy replay.
    """
    records = {ECHO: {}, STATE: {}}
    received = {}
    events = []
    for topic, timestamp, msg in bag_messages(bag, (ECHO, STATE, MOTION)):
        if topic == MOTION:
            events.append((timestamp, msg.motion_id))
            continue
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp in records[topic]:
            raise ValueError(f"Duplicate timestamp {stamp} on {topic}.")
        records[topic][stamp] = joint_values(msg, drives.hardware_names, effort=True)
        if topic == STATE:
            received[stamp] = timestamp

    commands, states = records[ECHO], records[STATE]
    stamps = np.array(sorted(commands.keys() & states.keys()), dtype=np.int64)
    if len(stamps) < 2:
        raise ValueError(f"No consecutive paired joint samples in {bag}.")
    times = np.array([received[k] for k in stamps], dtype=np.int64)
    cmd = np.stack([commands[k] for k in stamps])
    return Recording(
        stamps=stamps,
        time=(times - times[0]) * 1e-9,
        cmd=cmd,
        state=np.stack([states[k] for k in stamps]),
        motion=motion_labels(times, events) if events else np.full(len(stamps), "sport"),
        wheel=wheel_labels(drives, cmd),
        unmatched=len(commands) + len(states) - 2 * len(stamps),
        has_motion=bool(events),
    )


def predict_effort(
    drives: D1MaxActuators, recording: Recording, indices: np.ndarray, *, previous: bool
) -> np.ndarray:
    """Evaluate the configured kernels at measured states, resetting after every gap.

    Indices must be an ordered subset of recording.pairs. The echo alignment
    describes logging only. Hardware coordinates never enter the MuJoCo model.
    """
    predictions = np.empty((len(indices), 16))
    last = -1
    for row, now in enumerate(indices):
        if now - 1 != last:
            drives.reset()
        last = now
        idx = now - 1 if previous else now
        q, dq, _ = recording.state[now]
        target, speed, ff = recording.cmd[idx]
        predictions[row] = drives.step(
            q,
            dq,
            target,
            speed,
            (recording.stamps[now] - recording.stamps[now - 1]) * 1e-9,
            wheel_mode=recording.wheel[idx],
            motion=recording.motion[idx],
            feedforward=ff,
        )
    return predictions
