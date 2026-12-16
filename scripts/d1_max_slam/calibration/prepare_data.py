#!/usr/bin/env python3
"""Extract paired D1 Max AIRY scans from a ROS 2 bag without a ROS installation."""

import argparse
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from d1_max_slam.scan_pairs import DEFAULT_PAIR_TOLERANCE_MS, ScanPairs, stamp_ns


TOPICS = {"/front_lidar": "front", "/rear_lidar": "rear"}


def xyz(message):
    """Read finite XYZ values using the recorded field offsets and row strides."""
    fields = {f.name: f for f in message.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1 for k in "xyz"):
        raise ValueError("Each coordinate must be a scalar FLOAT32 field.")
    dtype = ">f4" if message.is_bigendian else "<f4"
    axes = [np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                       offset=fields[k].offset, strides=(message.row_step, message.point_step))
            for k in "xyz"]
    points = np.stack(axes, axis=-1).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1)].astype(np.float32, copy=False)


def prepare(bag, output, tolerance_ms):
    """Write matched scans and both original nanosecond timestamps to a new directory."""
    output.mkdir(parents=True, exist_ok=False)
    store = get_typestore(Stores.ROS2_HUMBLE)
    pairs = ScanPairs(tolerance_ms=tolerance_ms)
    counts = dict.fromkeys(TOPICS, 0)
    stamps = []
    with Reader(bag) as reader:
        selected = [c for c in reader.connections if c.topic in TOPICS]
        if {c.topic for c in selected} != set(TOPICS):
            raise ValueError("The bag must contain front and rear LiDAR topics.")
        for connection, _, raw in reader.messages(connections=selected):
            if connection.msgtype != "sensor_msgs/msg/PointCloud2":
                raise ValueError(f"Unexpected type on {connection.topic}.")
            message = store.deserialize_cdr(raw, connection.msgtype)
            side = TOPICS[connection.topic]
            expected = "rslidar_head" if side == "front" else "rslidar_tail"
            if message.header.frame_id != expected:
                raise ValueError(f"Expected frame {expected}, got {message.header.frame_id}.")
            counts[connection.topic] += 1
            pair = pairs.add(side, message)
            if pair is None:
                continue
            points = [xyz(msg) for msg in pair]
            if any(len(p) == 0 for p in points):
                continue
            np.savez(output / f"{len(stamps):06d}.npz", front=points[0], rear=points[1])
            stamps.append([stamp_ns(msg.header.stamp) for msg in pair])
        if not stamps:
            raise ValueError("No usable pairs found.")
        np.savez(output / "index.npz", stamps=np.asarray(stamps, dtype=np.int64),
                 start_ns=reader.start_time, tolerance_ms=tolerance_ms,
                 front_count=counts["/front_lidar"], rear_count=counts["/rear_lidar"])
    print(f"Saved {len(stamps)} pairs from {counts} to {output}.")


def main():
    """Parse the bag location and scan pairing options."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tolerance-ms", type=float, default=DEFAULT_PAIR_TOLERANCE_MS)
    args = parser.parse_args()
    prepare(args.bag, args.output, args.tolerance_ms)


if __name__ == "__main__":
    main()
