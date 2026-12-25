"""Stream D1 data and optionally handle manual control, SDK and jog requests on the RK."""

from collections import deque
import json
from math import isfinite
import os
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robot_common_interface.msg import (
    ControlServerCurrentRequesterInfo,
    ControlServerMcState,
    JointSensor,
)
from robot_common_interface.srv import GetBool
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


def stamp(msg):
    """Match command echoes to encoder samples using the source clock only."""
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def heartbeat_name(name):
    """Identify candidate endpoints for inspection only, without inferring a protocol."""
    return any(key in name.lower() for key in ("heartbeat", "heart_beat", "/hb", "_hb", "controlhb"))


def inspect_topics(node):
    """Inspect the actual ROS endpoints without sending commands or heartbeats."""
    commands, heartbeat, services, inputs = [], [], [], {}
    targets = {"robot_control_server", "robot_lowlevel_server", "joint_shm_controller"}

    def peer(info):
        """Keep the complete ROS node name when multiple namespaces are present."""
        return info.node_namespace.rstrip("/") + "/" + info.node_name

    try:
        for topic, types in node.get_topic_names_and_types():
            if "robot_common_interface/msg/JointCommand" in types:
                commands.append(dict(topic=topic, subscribers=node.count_subscribers(topic),
                                     publishers=node.count_publishers(topic)))
            if heartbeat_name(" ".join([topic, *types])) and len(heartbeat) < 12:
                pubs = node.get_publishers_info_by_topic(topic)
                subs = node.get_subscriptions_info_by_topic(topic)
                heartbeat.append(dict(topic=topic, types=types,
                                      sources=sorted({peer(p) for p in pubs})[:8],
                                      sinks=sorted({peer(s) for s in subs})[:8]))
        for service, types in node.get_service_names_and_types():
            if heartbeat_name(" ".join([service, *types])) or service.startswith("/robot_lowlevel_server/"):
                if not any("Parameters" in t for t in types):
                    services.append(dict(service=service, types=types))
        for name, namespace in node.get_node_names_and_namespaces():
            if name in targets:
                endpoints = node.get_subscriber_names_and_types_by_node(name, namespace)
                inputs[namespace.rstrip("/") + "/" + name] = [
                    topic for topic, _ in endpoints if "/_action/" not in topic
                    and topic not in ("/parameter_events", "/rosout")][:24]
    except RuntimeError:
        return None
    return dict(commands=commands[:12], heartbeat=heartbeat, services=services[:12], inputs=inputs)


def paired_imu(samples, joint_stamp):
    """Select the nearest IMU sample by ROS time and keep the MuJoCo wxyz order."""
    if not samples:
        return None
    timestamp, msg = min(samples, key=lambda item: abs(item[0] - joint_stamp))
    if timestamp <= 0:
        return None

    def available(values, covariance):
        """Preserve usable channels even if a different IMU channel is unavailable."""
        return values if covariance[0] != -1 and all(isfinite(x) for x in values) else None

    q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
    return dict(stamp=str(timestamp), frame=msg.header.frame_id,
                quaternion=available([q.w, q.x, q.y, q.z], msg.orientation_covariance),
                gyro=available([w.x, w.y, w.z], msg.angular_velocity_covariance),
                acceleration=available([a.x, a.y, a.z], msg.linear_acceleration_covariance))


def main(control_factory=None, drive_factory=None, preview_period=None):
    """Stream JSON and poll the RK clients while the SSH session is open."""
    rclpy.init(args=["--ros-args", "--disable-rosout-logs", "--disable-external-lib-logs"])
    node = rclpy.create_node(
        f"d1_motor_observer_{os.getpid()}", enable_rosout=False, start_parameter_services=False
    )
    recent = {}
    states = deque(maxlen=12)
    echoes = deque(maxlen=16)
    imus = deque(maxlen=12)

    def observe(key, msg):
        """Timestamp each topic independently and retain a short pairing window."""
        now = monotonic()
        if key == "state":
            states.append((now, msg))
        elif key == "echo":
            echoes.append((stamp(msg), msg))
        elif key == "imu":
            imus.append((stamp(msg), msg))
        else:
            recent[key] = (now, msg)

    def latest(key, ttl):
        """Expire old samples, retaining an asserted soft stop until explicitly cleared."""
        received, value = recent.get(key, (0, None))
        # A transient-local stop topic may publish only on transitions.
        if key == "sw" and value is not None and value.data:
            return value
        return value if monotonic() - received < ttl else None

    def subscribe(key, cls, topic, qos=qos_profile_sensor_data):
        """Subscribe with a distinct callback binding for each topic."""
        node.create_subscription(cls, topic, lambda msg: observe(key, msg), qos)

    subscribe("state", JointState, "/joint_shm_controller/joint_states")
    if preview_period:
        from sensor_msgs.msg import Imu
        subscribe("imu", Imu, "/imu_shm_publisher/imu_central")
    subscribe("echo", JointState, "/joint_shm_controller/joint_cmd_echo")
    subscribe("sensor", JointSensor, "/joint_shm_controller/joint_sensor")
    subscribe("owner", ControlServerCurrentRequesterInfo, "/robot_control_server/current_requester_info")
    subscribe("mc", ControlServerMcState, "/robot_control_server/mc_state")
    subscribe("hw", Bool, "/switch_controller/hw_estop/state")
    subscribe("sw", Bool, "/estop_controller/sw_estop/state",
              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    getter = node.create_client(GetBool, "/robot_lowlevel_server/is_enabled")
    control = control_factory(node) if control_factory else None
    if drive_factory:
        control.drive = drive_factory(node)
    if control:
        # SSH output backpressure must not delay handling a manual cancellation.
        os.set_blocking(1, False)
    pending = None
    next_check = next_frame = next_graph = 0
    graph = None
    last_stamp = -1
    last_fresh = 0
    quiet_since = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = monotonic()
            if pending is not None and pending.done():
                if not pending.exception():
                    recent["enabled"] = (now, pending.result().value)
                pending = None
            if now >= next_graph and not (control and control.drive and control.drive.active):
                graph = inspect_topics(node)
                next_graph = now + 3
            if now >= next_check and getter.service_is_ready():
                if pending is not None:
                    getter.remove_pending_request(pending)
                pending = getter.call_async(GetBool.Request())
                next_check = now + (0.5 if drive_factory else 2)
            if control:
                if (not states or now - states[-1][0] > 0.1 or now - last_fresh >= 0.15
                        or not control.motion_quiet(states[-1][1])):
                    quiet_since = None
                elif quiet_since is None:
                    quiet_since = now
                mc, owner = latest("mc", 0.5), latest("owner", 2.5)
                controller = owner.controller_name if owner else None
                quiet = quiet_since is not None and now - quiet_since >= 0.5
                # The low-level SDK flag is telemetry, independent of Action feedback.
                eligible = quiet and now - last_fresh < 0.15 and mc is not None and mc.motion_id == 4
                if not control.tick(eligible, controller, latest("enabled", 4.5)):
                    break
                if control.refresh_enabled:
                    # A query started before the change cannot verify the new state.
                    control.refresh_enabled = False
                    recent.pop("enabled", None)
                    if pending is not None:
                        getter.remove_pending_request(pending)
                        pending = None
                    next_check = 0
                if control.drive:
                    hw, sw = latest("hw", 0.6), latest("sw", 2.5)
                    sensor = latest("sensor", 2.5)
                    sample = states[-1][1] if states else None
                    healthy = (sample is not None and now - states[-1][0] < 0.05
                               and now - last_fresh < 0.15 and mc is not None and mc.motion_id == 4
                               and hw is not None and not hw.data and not (sw and sw.data)
                               and sensor is not None and len(sensor.error) == len(sensor.name) == 16
                               and set(sensor.name) == set(sample.name)
                               and all(len(row) == 16 and all(isfinite(x) for x in row)
                                       for row in (sample.position, sample.velocity, sample.effort)))
                    control.drive.tick(control, controller, latest("enabled", 1.0), sample,
                                       healthy, quiet, sensor)
            if now < next_frame or not states:
                continue
            cached = dict(echoes)
            if preview_period:
                # Allow one encoder period for the matching IMU callback to arrive.
                received, state = states[-2] if len(states) > 1 else states[-1]
                next_frame += preview_period
                if next_frame <= now:
                    next_frame = now + preview_period
            else:
                next_frame = now + 0.05
                received, state = next(
                    ((t, m) for t, m in reversed(states) if stamp(m) in cached and stamp(m) > last_stamp),
                    states[-1],
                )
            if now - received > 0.1 or stamp(state) <= last_stamp:
                continue
            last_stamp = stamp(state)
            last_fresh = now
            echo = cached.get(last_stamp)
            mc, owner = latest("mc", 0.5), latest("owner", 2.5)
            sensors = latest("sensor", 2.5)
            hw, sw = latest("hw", 0.6), latest("sw", 2.5)
            frame = {
                "stamp": str(last_stamp), "names": state.name, "q": list(state.position),
                "v": list(state.velocity), "effort": list(state.effort),
                "echo": dict(zip(echo.name, echo.position)) if echo else {},
                "echoVelocity": dict(zip(echo.name, echo.velocity)) if echo and len(echo.velocity) == 16 else {},
                "sensor": dict(zip(sensors.name, zip(sensors.temp, sensors.voltage,
                                                      sensors.error))) if sensors else {},
                "sensorComplete": bool(sensors and len(sensors.name) == len(sensors.error)
                                       == len(sensors.error_msg) == 16 and set(sensors.name) == set(state.name)),
                "sensorMessages": {n: msg[:120] for n, msg in zip(sensors.name, sensors.error_msg)
                                   if msg} if sensors else {},
                "owner": owner.controller_name if owner else None,
                "ownerStamp": recent["owner"][0] if owner else None,
                "motion": mc.motion_id if mc else None, "mode": mc.mode_id if mc else None,
                "control": mc.cur_ctrl_mode if mc else None,
                "enabled": latest("enabled", 4.5),
                "interfaces": graph,
                "hw": hw.data if hw else None, "sw": sw.data if sw else None,
            }
            if preview_period:
                frame["imu"] = paired_imu(imus, last_stamp)
                frame["sensorStamp"] = str(stamp(sensors)) if sensors else None
                frame["motionStamp"] = str(mc.time_stamp) if mc else None
                frame["motionMode"] = mc.cur_motion_mode if mc else None
            if control:
                frame["request"] = control.snapshot(frame["stamp"], eligible, controller, frame["enabled"])
                frame["request"]["quiet"] = quiet
                if control.drive:
                    frame["drive"] = control.drive.snapshot(frame["stamp"], control)
            try:
                data = json.dumps(frame, allow_nan=False, separators=(",", ":"))
                if control:
                    # Drop an incomplete sample if the pipe fills. The receiver
                    # validates each newline-delimited record before using it.
                    os.write(1, (data + "\n").encode())
                else:
                    print(data, flush=True)
            except (ValueError, BlockingIOError):
                continue
    except (ExternalShutdownException, BrokenPipeError, KeyboardInterrupt):
        pass
    except RuntimeError:
        # ROS can invalidate its wait set between ok() and spin_once() on SIGTERM.
        if rclpy.ok():
            raise
    finally:
        if control:
            control.close()
        node.destroy_node()
        rclpy.try_shutdown()
