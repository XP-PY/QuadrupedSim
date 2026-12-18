"""Acquire one synchronized RGB-D observation with its capture-time transform."""

import time

import message_filters
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from visual_grasping.interfaces import Observation


def simulated_camera_qos():
    """Match the MuJoCo publisher and keep a short history for aligned triplets."""
    return QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)


def image_array(message, dtype, channels):
    """Decode a ROS image, honoring row stride and byte order."""
    order = ">" if message.is_bigendian else "<"
    sample = np.dtype(dtype).newbyteorder(order)
    return np.ndarray(
        (message.height, message.width, channels), dtype=sample, buffer=message.data,
        strides=(message.step, channels * sample.itemsize, sample.itemsize),
    ).copy()


def transform_matrix(message):
    """Convert a TF transform into a 4 x 4 homogeneous matrix."""
    value = message.transform
    xyz, quaternion = value.translation, value.rotation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(
        (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    ).as_matrix()
    matrix[:3, 3] = xyz.x, xyz.y, xyz.z
    return matrix


class Camera:
    """Hold the latest aligned camera messages and listen to TF."""

    def __init__(self, node):
        """Request reliable delivery for each component of the simulated RGB-D stream."""
        self.node = node
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        self.messages = None
        self.subscriptions = [
            message_filters.Subscriber(node, message_type, name, qos_profile=simulated_camera_qos())
            for message_type, name in (
                (Image, "/wrist_camera/color"), (Image, "/wrist_camera/depth"),
                (CameraInfo, "/wrist_camera/camera_info"),
            )
        ]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.subscriptions, 8, 0.015)
        self.sync.registerCallback(self._receive)

    def _receive(self, rgb, depth, info):
        """Save a synchronized set for the next observation request."""
        self.messages = rgb, depth, info

    def capture(self, planning_frame, after_ns, timeout=12.0):
        """Return a fresh aligned frame for which the capture-time TF is available.

        Raises:
            TimeoutError: No new synchronized image with a valid TF arrived in time.
            ValueError: Images are not aligned or use an unsupported encoding.
        """
        deadline = time.monotonic() + timeout
        last_error = "no synchronized images"
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.messages is None:
                continue
            rgb, depth, info = self.messages
            stamp = Time.from_msg(depth.header.stamp)
            if stamp.nanoseconds <= after_ns:
                last_error = "the synchronized frame predates the observation request"
                continue
            if len({rgb.header.frame_id, depth.header.frame_id, info.header.frame_id}) != 1:
                raise ValueError("RGB-D input must be aligned to one optical frame.")
            if (rgb.width, rgb.height) != (depth.width, depth.height) or (
                (info.width, info.height) != (depth.width, depth.height)
            ):
                raise ValueError("RGB, depth, and calibration resolutions must agree.")
            try:
                transform = self.buffer.lookup_transform(planning_frame, depth.header.frame_id, stamp)
            except TransformException as error:
                last_error = str(error)
                continue
            if rgb.encoding not in ("rgb8", "bgr8"):
                raise ValueError(f"Unsupported color encoding: {rgb.encoding}.")
            color = image_array(rgb, np.uint8, 3)
            if rgb.encoding == "bgr8":
                color = color[..., ::-1].copy()
            if depth.encoding == "32FC1":
                depth_m = image_array(depth, np.float32, 1)[..., 0].astype(np.float32)
            elif depth.encoding == "16UC1":
                depth_m = image_array(depth, np.uint16, 1)[..., 0].astype(np.float32) * 0.001
            else:
                raise ValueError(f"Unsupported depth encoding: {depth.encoding}.")
            return Observation(
                color, depth_m, np.asarray(info.k).reshape(3, 3), stamp.nanoseconds,
                depth.header.frame_id, planning_frame, transform_matrix(transform),
            )
        raise TimeoutError(f"Timed out waiting for a fresh RGB-D observation: {last_error}.")
