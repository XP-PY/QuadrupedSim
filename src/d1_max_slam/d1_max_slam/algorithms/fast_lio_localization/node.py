#!/usr/bin/env python3
"""Expose FAST-LIO localization in the D1 Max map, odom and base frames."""

import numpy as np
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster

from d1_max_slam.algorithms.fast_lio_localization.profile import ORIGINAL, topic_prefix, upstream_seed
from d1_max_slam.lidar_extrinsics import ros_transform
from d1_max_slam.localization import TrackingState, base_twist, initial_pose, read_profile, rigid_pose


def matrix(pose):
    """Read a ROS pose and reject invalid positions or orientations."""
    p, q = pose.position, pose.orientation
    return rigid_pose([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def pose_message(transform):
    """Convert a rigid transform to a geometry_msgs pose."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = transform[:3, 3].tolist()
    pose.orientation = ros_transform(transform).rotation
    return pose


def seconds(stamp):
    """Return a ROS header timestamp in seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def prior_cloud(path, voxel_size, map_from_pcd, frame):
    """Build a read-only RViz preview using the same voxel size and map origin as ICP."""
    import open3d as o3d

    cloud = o3d.io.read_point_cloud(path).voxel_down_sample(voxel_size)
    if not len(cloud.points):
        raise ValueError(f"Cannot display empty localization map at {path}.")
    xyz = np.asarray(cloud.transform(map_from_pcd).points, dtype="<f4")
    fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate("xyz")]
    return PointCloud2(header=Header(frame_id=frame), height=1, width=len(xyz), fields=fields,
                       point_step=12, row_step=xyz.nbytes, data=xyz.tobytes())


class LocalizationAdapter(Node):
    """Translate the physical frames and gate outputs from the three upstream nodes."""

    def __init__(self):
        """Load the launch-time calibration and wait for the first local pose."""
        super().__init__("fast_lio_localization_adapter")
        profile = read_profile(self.declare_parameter("experiment_config", "").value)
        self.algorithm = profile["algorithm"]
        private = topic_prefix(self.algorithm)
        self.last_scan = None
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.odom_frame = profile.get("odom_frame", "odom")
        self.tf = TransformBroadcaster(self) if profile.get("publish_tf", True) else None
        identity = np.eye(4).ravel().tolist()
        self.map_from_pcd = np.array(self.declare_parameter("map_from_pcd", identity).value).reshape(4, 4)
        self.imu_from_base = np.array(self.declare_parameter("imu_from_base", identity).value).reshape(4, 4)
        self.state = TrackingState(
            self.declare_parameter("odom_timeout_s", 1.0).value,
            self.declare_parameter("correction_timeout_s", 6.0).value,
        )
        self.pending = initial_pose(profile["initial_pose"])
        self.previous = None
        self.map_from_odom = None
        self.last_status = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Topic-based initialization needs an aligned reference before any
        # corrected scan exists. Avoid a second map load on headless robots.
        if profile["map"].get("publish", self.pending is None):
            path = self.declare_parameter("map_path", "").value
            voxel = self.declare_parameter("map_voxel_size", 0.4).value
            self.map_pub = self.create_publisher(PointCloud2, "/localization/map", qos)
            self.map_pub.publish(prior_cloud(path, voxel, self.map_from_pcd, self.map_frame))
        self.status_pub = self.create_publisher(String, "/localization/status", qos)
        self.seed_pub = self.create_publisher(PoseWithCovarianceStamped, private + "initialpose", 1)
        self.odom_pub = self.create_publisher(Odometry, "/localization/odometry", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/localization/pose", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/localization/cloud", 2)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.reseed, 1)
        self.create_subscription(Odometry, private + "Odometry", self.on_odom, 10)
        self.create_subscription(Odometry, private + "map_to_odom", self.on_correction, 10)
        if self.algorithm == ORIGINAL:
            self.create_subscription(Odometry, private + "localization", self.on_fusion, 2)
            self.create_subscription(PointCloud2, private + "cur_scan_in_map", self.on_cloud, 2)
        else:
            self.create_subscription(PoseStamped, private + "pose_stamped", self.on_pose, 2)
            self.create_subscription(PointCloud2, private + "corrected_current_pcd", self.on_cloud, 2)
        self.create_timer(0.1, self.check_status)
        self.check_status()

    def now(self):
        """Use the ROS clock shared with ICP, including during bag playback."""
        return self.get_clock().now().nanoseconds * 1e-9

    def reseed(self, msg):
        """Withdraw the previous global pose immediately on a valid new base seed."""
        if msg.header.frame_id.lstrip("/") != self.map_frame:
            self.get_logger().warning(f"Ignoring initial pose outside {self.map_frame}.")
            return
        try:
            self.pending = matrix(msg.pose.pose)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        self.state.reset()
        self.map_from_odom = None
        self.check_status()

    def ready_for_seed(self, now):
        """Wait for the upstream listeners and, for the original, an ICP scan."""
        if not self.state.fresh_odom(now):
            return False
        listeners = self.seed_pub.get_subscription_count()
        if self.algorithm == ORIGINAL:
            # The original consumes the seed only in its callback. Its scan
            # echo confirms that ICP has received a cloud before initialization.
            return (listeners >= 1 and self.last_scan is not None
                    and 0 <= now - self.last_scan <= self.state.odom_timeout)
        return listeners >= 2

    def check_status(self):
        """Deliver a pending seed to the upstream listeners and report transitions."""
        now = self.now()
        if self.pending is not None and self.ready_for_seed(now):
            seed = PoseWithCovarianceStamped()
            seed.header = Header(frame_id="pcd", stamp=self.get_clock().now().to_msg())
            seed.pose.pose = pose_message(upstream_seed(
                self.algorithm, self.map_from_pcd, self.pending, self.imu_from_base, self.previous[1],
            ))
            self.seed_pub.publish(seed)
            self.pending = None
            self.state.seed = seconds(seed.header.stamp)
        status = "initializing" if self.pending is not None else self.state.status(now)
        if status != self.last_status:
            self.status_pub.publish(String(data=status))
            self.get_logger().info(f"Localization status: {status}")
            self.last_status = status
        return status == "tracking"

    def broadcast(self, header, child, transform):
        """Publish a dynamic transform at the odometry measurement time if enabled."""
        if self.tf is not None:
            self.tf.sendTransform(TransformStamped(
                header=header, child_frame_id=child, transform=ros_transform(transform),
            ))

    def on_odom(self, msg):
        """Keep local base odometry continuous across global registration changes."""
        stamp = msg.header.stamp
        instant = seconds(stamp)
        current = matrix(msg.pose.pose) @ self.imu_from_base
        odom = Odometry(header=Header(frame_id=self.odom_frame, stamp=stamp), child_frame_id=self.base_frame)
        odom.pose.pose = pose_message(current)
        if self.previous is not None:
            time, previous = self.previous
            if instant <= time:
                return
            if instant - time <= self.state.odom_timeout:
                linear, angular = base_twist(previous, current, instant - time)
                twist = odom.twist.twist
                twist.linear.x, twist.linear.y, twist.linear.z = linear.tolist()
                twist.angular.x, twist.angular.y, twist.angular.z = angular.tolist()
        self.previous = instant, current
        self.state.update_odom(self.now())
        self.odom_pub.publish(odom)
        self.broadcast(odom.header, self.base_frame, current)
        if self.check_status():
            self.broadcast(Header(frame_id=self.map_frame, stamp=stamp), self.odom_frame, self.map_from_odom)

    def on_correction(self, msg):
        """Store only corrections accepted by upstream ICP after initialization."""
        if self.state.accept(seconds(msg.header.stamp), self.now()):
            self.map_from_odom = self.map_from_pcd @ matrix(msg.pose.pose)
            self.check_status()

    def on_fusion(self, msg):
        """Extract the fused IMU pose from the original ROS 2 Odometry output."""
        self.on_pose(PoseStamped(header=msg.header, pose=msg.pose.pose))

    def on_pose(self, msg):
        """Convert the official transform fusion result to a map-frame base pose."""
        if self.check_status() and seconds(msg.header.stamp) >= self.state.seed:
            pose = self.map_from_pcd @ matrix(msg.pose) @ self.imu_from_base
            msg.header.frame_id = self.map_frame
            msg.pose = pose_message(pose)
            self.pose_pub.publish(msg)

    def on_cloud(self, msg):
        """Move the upstream packed little-endian XYZ cloud into the public map."""
        self.last_scan = self.now()
        if self.check_status() and seconds(msg.header.stamp) >= self.state.seed:
            # The original echoes the odometry cloud. LimX applies ICP before
            # publishing. ros2_numpy leaves row_step unset on XYZ-only clouds.
            transform = self.map_from_odom if self.algorithm == ORIGINAL else self.map_from_pcd
            xyz = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3)
            xyz[:] = xyz @ transform[:3, :3].T + transform[:3, 3]
            msg.row_step = msg.width * msg.point_step
            msg.header.frame_id = self.map_frame
            self.cloud_pub.publish(msg)


def main(args=None):
    """Spin until the localization experiment shuts down, then release ROS resources."""
    rclpy.init(args=args)
    node = LocalizationAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
