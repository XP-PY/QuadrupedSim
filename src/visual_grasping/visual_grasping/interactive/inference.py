"""Discover the inference servers required by an interactive session."""

import socket

import msgpack
import zmq

from visual_grasping.configuration import SERVO_STRATEGIES
from visual_grasping.perception.grasp_generation import anygrasp


def endpoints(pipeline):
    """Return only the model services selected by the pipeline configuration."""
    ports = {}
    if pipeline["target_selector"] == "sam3":
        ports["sam3"] = int(pipeline.get("sam3_port", 5557))
    if pipeline["grasp_generator"] == "graspgenx":
        ports["graspgenx"] = int(pipeline.get("graspgenx_port", 5556))
    elif pipeline["grasp_generator"] == "anygrasp":
        ports["anygrasp"] = int(pipeline.get("anygrasp_port", 8117))
    if len(set(ports.values())) != len(ports) or any(not 0 < p < 65536 for p in ports.values()):
        raise ValueError("Each inference service requires a distinct port in the range 1-65535.")
    return ports


def listening(port):
    """Check whether a local port is occupied before launching a new server."""
    with socket.socket() as sock:
        sock.settimeout(0.3)
        return sock.connect_ex(("127.0.0.1", port)) == 0


def healthy(name, port, timeout_ms=500):
    """Verify that the configured endpoint understands the expected health request."""
    if name == "anygrasp":
        return anygrasp.healthy(port, timeout_ms)
    with zmq.Context.instance().socket(zmq.REQ) as sock:
        sock.setsockopt(zmq.LINGER, 0)
        sock.connect(f"tcp://127.0.0.1:{port}")
        sock.send(msgpack.packb({"action": "health"}, use_bin_type=True))
        if not sock.poll(timeout_ms):
            return False
        try:
            reply = msgpack.unpackb(sock.recv(), raw=False)
        except (TypeError, ValueError):
            return False
        # The upstream GraspGen-X server only includes the status field.
        return (isinstance(reply, dict) and reply.get("status") == "ok"
                and reply.get("service", "graspgenx") == name)


def pending_service(node, pipeline):
    """Return the first missing simulator or inference dependency, or None when ready."""
    from rclpy.action import get_action_names_and_types

    actions = {name for name, _ in get_action_names_and_types(node)}
    required = {"/move_action", "/nova5_group_controller/follow_joint_trajectory",
                "/gripper_controller/gripper_cmd", "/nova5_gripper/gripper_cmd"}
    if not required.issubset(actions) or not node.count_publishers("/wrist_camera/depth"):
        return "simulator"
    if pipeline.get("control_strategy") in SERVO_STRATEGIES:
        if "/servo_node/start_servo" not in dict(node.get_service_names_and_types()):
            return "MoveIt Servo"
    for name, port in endpoints(pipeline).items():
        if not healthy(name, port, 200):
            return name
    return None
