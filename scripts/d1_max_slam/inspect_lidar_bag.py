#!/usr/bin/env python3
"""Check the two Airy point and IMU streams before offline KISS-SLAM replay."""

import argparse
import json
from pathlib import Path

import numpy as np
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_msgs.msg import TFMessage

from d1_max_slam.scan_pairs import DEFAULT_PAIR_TOLERANCE_MS, ScanPairs
from evaluate_slam import DEFAULT_CLOUDS, NS_PER_SECOND, stamp


def timing(values):
    """Report the acquisition-stamp cadence and any duplicates or reversals."""
    intervals = np.diff(values)
    positive = intervals[intervals > 0]
    return {
        "samples": len(values),
        "median_hz": float(NS_PER_SECOND / np.median(positive)) if len(positive) else None,
        "non_increasing": int(np.count_nonzero(intervals <= 0)),
    }


def nearest_skew(stamps, reference):
    """Measure absolute nearest-neighbor skew without inferring clock corrections."""
    if not len(stamps) or not len(reference):
        return None
    times = np.sort(reference)
    indices = np.searchsorted(times, stamps)
    left = times[np.maximum(0, indices - 1)]
    right = times[np.minimum(len(times) - 1, indices)]
    error = np.minimum(np.abs(left - stamps), np.abs(right - stamps)) / 1e6
    return dict(zip(("median_ms", "p95_ms", "max_ms"), np.percentile(error, (50, 95, 100)).tolist()))


def layout(cloud):
    """Describe the actual point fields and raw timing ranges without assuming units."""
    fields = {item.name: [int(item.datatype), int(item.count)] for item in cloud.fields}
    samples = {}
    for key in ("time_offset_s", "time", "t", "timestamp", "ring"):
        if key in fields and fields[key][1] == 1:
            values = read_points(cloud, field_names=[key])[key]
            valid = values[np.isfinite(values)]
            if len(valid):
                samples[key] = [valid.min().item(), valid.max().item()]
    return {"fields_datatype_count": fields, "point_step": int(cloud.point_step),
            "first_cloud_ranges": samples}


def inspect_bag(path, pair_tolerance_ms=DEFAULT_PAIR_TOLERANCE_MS):
    """Inspect recorded frames, extrinsics and one-to-one pairing in bag order."""
    matcher = ScanPairs(tolerance_ms=pair_tolerance_ms)
    sides = dict(zip(DEFAULT_CLOUDS, ("front", "rear"), strict=True))
    matched = 0
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path)), ConverterOptions("", ""))
    streams = {name: PointCloud2 for name in DEFAULT_CLOUDS}
    streams.update({f"{name}/imu": Imu for name in DEFAULT_CLOUDS})
    streams["/tf_static"] = TFMessage
    available = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    selected = {key: cls for key, cls in streams.items()
                if available.get(key) == f"{cls.__module__.split('.')[0]}/msg/{cls.__name__}"}
    if not selected:
        raise ValueError("No compatible D1 Max LiDAR, IMU or static TF topics found.")
    reader.set_filter(StorageFilter(topics=list(selected)))
    times = {name: [] for name in streams if name != "/tf_static"}
    frames = {name: set() for name in times}
    clouds, transforms = {}, {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        message = deserialize_message(data, selected[topic])
        if topic == "/tf_static":
            for item in message.transforms:
                if item.header.frame_id != "base_link":
                    continue
                p, q = item.transform.translation, item.transform.rotation
                transforms[item.child_frame_id] = {
                    "xyz_m": [p.x, p.y, p.z], "quaternion_xyzw": [q.x, q.y, q.z, q.w],
                }
            continue
        times[topic].append(stamp(message))
        frames[topic].add(message.header.frame_id)
        if topic in sides:
            if matcher.add(sides[topic], message) is not None:
                matched += 1
            if topic not in clouds:
                clouds[topic] = layout(message)

    front, rear = (times[name] for name in DEFAULT_CLOUDS)
    exact = len(set(front).intersection(rear))
    total = max(len(front), len(rear), 1)
    return {
        "missing_or_wrong_type": sorted(streams.keys() - selected.keys()),
        "streams": {name: {**timing(values), "frames": sorted(frames[name])}
                    for name, values in times.items()},
        "clouds": clouds,
        "direct_base_link_transforms": transforms,
        "frames_without_direct_tf": sorted(set().union(*frames.values()) - transforms.keys() - {"base_link"}),
        "exact_unique_pairs": exact,
        "exact_pair_fraction": exact / total,
        "pair_tolerance_ms": matcher.tolerance_ns / 1e6,
        "matched_pairs": matched,
        "pair_fraction": matched / total,
        "front_to_rear": nearest_skew(front, rear),
        "lidar_to_imu": {key: nearest_skew(times[key], times[f"{key}/imu"]) for key in DEFAULT_CLOUDS},
    }


def main():
    """Print a JSON inventory without sending commands or modifying the recording."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="Directory of a ROS 2 bag.")
    parser.add_argument("--pair-tolerance-ms", type=float, default=DEFAULT_PAIR_TOLERANCE_MS,
                        help="Maximum dual LiDAR header skew in ms (default: %(default)s).")
    args = parser.parse_args()
    try:
        print(json.dumps(inspect_bag(args.bag, args.pair_tolerance_ms), indent=2))
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Bag inspection failed: {error}\n")


if __name__ == "__main__":
    main()
