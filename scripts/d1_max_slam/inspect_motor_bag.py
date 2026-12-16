#!/usr/bin/env python3
"""Inspect original JointState samples in an onboard rosbag2 trial without replay."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import subprocess

import numpy as np
import yaml


ECHO = "/joint_shm_controller/joint_cmd_echo"
STATE = "/joint_shm_controller/joint_states"
JOINT_TYPE = "sensor_msgs/msg/JointState"
AXES = 16
FIELDS = ("position", "velocity", "effort")
NS = 1_000_000_000


def write_notes(trial, notes):
    """Atomically replace the trial description, leaving raw bag files untouched."""
    temporary = trial / "motor_notes.yaml.tmp"
    temporary.write_text(yaml.safe_dump(notes, allow_unicode=True, sort_keys=False), encoding="utf-8")
    temporary.replace(trial / "motor_notes.yaml")


def timing(stamps, source):
    """Summarize positive intervals and report unusable timestamps separately."""
    differences = np.diff(np.asarray(stamps, dtype=np.int64))
    positive = differences[differences > 0] / 1e6
    span = stamps[-1] - stamps[0] if stamps else 0
    return {
        "time_source": source, "count": len(stamps),
        "hz": round((len(stamps) - 1) * NS / span, 3) if span > 0 else None,
        "median_ms": float(np.median(positive)) if positive.size else None,
        "p95_ms": float(np.percentile(positive, 95)) if positive.size else None,
        "max_gap_ms": float(positive.max()) if positive.size else None,
        "zero": stamps.count(0), "repeated": int(np.sum(differences == 0)),
        "backwards": int(np.sum(differences < 0)),
    }


def wheel(name):
    """Recognize the onboard foot joint names and conventional wheel labels."""
    return "foot" in name.lower() or "wheel" in name.lower()


class JointStream:
    """Accumulate per-name diagnostics without reordering or modifying any sample."""

    def __init__(self):
        """Initialize separate receive and header clocks for a single topic."""
        self.received = []
        self.headers = []
        self.names = []
        self.errors = Counter()
        self.previous = {}
        self.values = {}

    def add(self, msg, recorded):
        """Check one JointState and update the extrema of each valid named array."""
        self.received.append(recorded)
        self.headers.append(msg.header.stamp.sec * NS + msg.header.stamp.nanosec)
        names = list(msg.name)
        unique = set(names)
        if not self.names:
            self.names = names
        if len(names) != AXES or len(unique) != AXES or "" in unique:
            self.errors["invalid_axis_names"] += 1
        if unique != set(self.names):
            self.errors["changed_names"] += 1
        elif names != self.names:
            self.errors["changed_order"] += 1
        for field in FIELDS:
            array = getattr(msg, field)
            if not array:
                self.errors[field + "_empty"] += 1
                continue
            if len(array) != len(names):
                self.errors[field + "_length"] += 1
                continue
            for name, value in zip(names, array):
                if not math.isfinite(value):
                    self.errors[field + "_nonfinite"] += 1
                    continue
                axis = self.values.setdefault(name, {})
                if field not in axis:
                    axis[field] = {"min": value, "max": value, "count": 0}
                stat = axis[field]
                stat["min"] = min(stat["min"], value)
                stat["max"] = max(stat["max"], value)
                stat["count"] += 1
                if field == "position" and wheel(name):
                    if abs(value - self.previous.get(name, value)) > math.pi:
                        self.errors["wheel_jump:" + name] += 1
                    self.previous[name] = value

    def report(self):
        """Return both clocks, zero-only fields and observed ranges by original name."""
        result = timing(self.received, "bag_receive_ns")
        result.update(
            header=timing(self.headers, "header_stamp_ns"),
            names=self.names, anomalies=dict(self.errors), axes=self.values,
            zero_fields=[f"{name}.{field}" for name, axis in self.values.items()
                         for field, stat in axis.items() if stat["min"] == stat["max"] == 0],
        )
        return result


def compare(echo, state, origin):
    """Check shared coverage and changes without interpreting noise as verified motion."""
    covered = all(len(stream.names) == len(set(stream.names)) == AXES
                  and not stream.errors["invalid_axis_names"] and not stream.errors["changed_names"]
                  for stream in (echo, state)) and set(echo.names) == set(state.names)
    overlap = None
    if echo.received and state.received:
        first = max(echo.received[0], state.received[0])
        last = min(echo.received[-1], state.received[-1])
        if first < last:
            overlap = [(first - origin) / NS, (last - origin) / NS]
    varied = []
    missing_fields = []
    for name in state.names:
        field = "velocity" if wheel(name) else "position"
        stats = [stream.values.get(name, {}).get(field) for stream in (echo, state)]
        if not all(stats):
            missing_fields.append(f"{name}.{field}")
        elif all(item["max"] > item["min"] for item in stats):
            varied.append(name)
    if not state.received:
        use = "no_feedback"
    elif not echo.received or not varied or not overlap:
        use = "feedback_only"
    elif not covered or missing_fields:
        use = "partial"
    else:
        use = "review_motion"
    return {"axes_match_16": covered, "overlap_s": overlap, "varying_axes": varied,
            "missing_target_or_feedback": missing_fields, "usable_for": use}


def segments(markers, origin, end):
    """Convert operator marks from the recorder clock to bounded bag-relative intervals."""
    result = []
    for index, mark in enumerate(markers):
        start = max(origin, mark["time_ns"])
        stop = min(end, markers[index + 1]["time_ns"]) if index + 1 < len(markers) else end
        if stop > start:
            result.append({"action": mark["action"], "start_s": (start - origin) / NS,
                           "end_s": (stop - origin) / NS, "notes": mark.get("notes")})
    return result


class SegmentCheck:
    """Check simultaneous name-matched targets and feedback in a user-marked interval."""

    def __init__(self):
        """Keep only first values, varying names and receive-time bounds per stream."""
        self.first = {ECHO: {}, STATE: {}}
        self.changed = {ECHO: set(), STATE: set()}
        self.bounds = {}

    def add(self, topic, msg, recorded):
        """Observe leg positions and wheel velocities without unwrapping or filling values."""
        self.bounds.setdefault(topic, [recorded, recorded])[1] = recorded
        for index, name in enumerate(msg.name):
            values = msg.velocity if wheel(name) else msg.position
            if len(values) == len(msg.name) and math.isfinite(values[index]):
                if self.first[topic].setdefault(name, values[index]) != values[index]:
                    self.changed[topic].add(name)

    def report(self):
        """Report variation for review without classifying sensor noise as movement."""
        overlap = 0
        if len(self.bounds) == 2:
            start = max(t[0] for t in self.bounds.values())
            overlap = max(0, min(t[1] for t in self.bounds.values()) - start)
        return {"overlap_s": overlap / NS,
                "varying_axes": sorted(self.changed[ECHO] & self.changed[STATE]) if overlap else []}


def inspect_trial(trial):
    """Read recorded samples and update trial notes even if an optional topic is missing."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from sensor_msgs.msg import JointState

    notes = yaml.safe_load((trial / "motor_notes.yaml").read_text(encoding="utf-8"))
    bag = trial / notes["motor_bag_path"]
    with (trial / "motor_bag_info.txt").open("w", encoding="utf-8") as info:
        subprocess.run(["ros2", "bag", "info", bag.name], cwd=trial, stdout=info,
                       stderr=subprocess.STDOUT, check=False)
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {row["topic_metadata"]["name"]: row["message_count"] for row in meta["topics_with_message_count"]}
    notes["topic_counts"] = counts
    expected = notes.get("requested_topics", [ECHO, STATE])
    notes["missing_topics"] = [t for t in expected if not counts.get(t)]
    notes["storage_id"] = meta["storage_identifier"]
    origin = meta["starting_time"]["nanoseconds_since_epoch"]
    duration = meta["duration"]["nanoseconds"]
    notes["duration_s"] = duration / NS
    streams = {ECHO: JointStream(), STATE: JointStream()}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id=notes["storage_id"]), ConverterOptions("", ""))
    if reader.has_next():
        _, _, origin = reader.read_next()
        reader.seek(origin)
    notes["segment_origin_ns"] = origin if meta["message_count"] else None
    if notes.get("markers"):
        notes["segments"] = segments(notes["markers"], origin, origin + duration)
    intervals = [s for s in notes.get("segments", []) if s.get("start_s") is not None
                 and s.get("end_s") is not None]
    checks = [SegmentCheck() for _ in intervals]
    current = 0
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    selected = [t for t in streams if types.get(t) == JOINT_TYPE]
    if selected:
        reader.set_filter(StorageFilter(topics=selected))
        while reader.has_next():
            topic, payload, recorded = reader.read_next()
            msg = deserialize_message(payload, JointState)
            streams[topic].add(msg, recorded)
            elapsed = (recorded - origin) / NS
            while current < len(intervals) and elapsed >= intervals[current]["end_s"]:
                current += 1
            if current < len(intervals) and elapsed >= intervals[current]["start_s"]:
                checks[current].add(topic, msg, recorded)
    for interval, check in zip(intervals, checks):
        interval["joint_check"] = check.report()
    notes["echo_stats"] = streams[ECHO].report()
    notes["state_stats"] = streams[STATE].report()
    notes["joint_names"] = streams[STATE].names or streams[ECHO].names
    notes["quality"] = compare(streams[ECHO], streams[STATE], origin)
    notes["quality"]["count_mismatch"] = [
        topic for topic, stream in streams.items() if len(stream.received) != counts.get(topic, 0)
    ]
    write_notes(trial, notes)
    return notes


def inspect_all(trial):
    """Inspect the motor streams first so a LiDAR inspection error cannot lose their report."""
    from inspect_lidar_bag import inspect_bag

    notes = inspect_trial(trial)
    try:
        lidar = inspect_bag(trial / "bag")
    except (ValueError, RuntimeError, OSError) as error:
        lidar = {"error": str(error)}
    (trial / "inspection.json").write_text(json.dumps(lidar, indent=2) + "\n", encoding="utf-8")
    return notes


def main():
    """Recompute inspection results from a completed local trial without any ROS playback."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path, help="Trial directory containing motor_notes.yaml and bag/")
    notes = inspect_all(parser.parse_args().trial)
    print(json.dumps(notes["quality"], indent=2))


if __name__ == "__main__":
    main()
