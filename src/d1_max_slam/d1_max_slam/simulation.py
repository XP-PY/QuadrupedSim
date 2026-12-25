#!/usr/bin/env python3
"""Publish simulated D1 Max Airy point clouds and inertial measurements."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
import mujoco
from mujoco_lidar import scan_gen
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock as ClockMessage
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
import yaml

from d1_max_slam.acquisition import PROFILES, Acquisition, firing_order
from d1_max_slam.manual_motion import ManualMotion
from d1_max_slam.point_cloud import point_cloud


_BASE_BODY = "BASE_LINK"
_NS_PER_SECOND = 1_000_000_000
# MuJoCo 3.12 requires an extra output slot even when surface normals are unused.
_NEW_SENSOR_API = mujoco.mj_version() >= 3012000
_RAY_NORMALS = (None,) if _NEW_SENSOR_API else ()
_RAY_GROUPS = np.array([1, 0, 0, 1, 0, 1], dtype=np.uint8)


def add_sensor_site(mount, frame, config):
    """Attach a sensor site whose position and fixed-axis RPY are mount-relative."""
    rotation = np.empty(4)
    mujoco.mju_euler2Quat(rotation, np.asarray(config["rpy_rad"], dtype=float), "XYZ")
    return mount.add_site(name=frame, pos=config["xyz_m"], quat=rotation, size=[0.005] * 3)


def load_model(path, lidars, boxes, environment=None):
    """Compile the D1 Max model with Airy sensors and optional MJCF scenery."""
    scene = mujoco.MjSpec.from_file(str(path))
    if environment is not None:
        # Imported environments provide their own floor bounds and surface heights.
        ground = scene.geom("ground")
        if ground is not None:
            scene.delete(ground)
        scenery = mujoco.MjSpec.from_file(str(environment))
        scene.attach(scenery, prefix="environment_", frame=scene.worldbody.add_frame())
    # The chassis CAD includes both radomes and the physical collision box
    # encloses their origins. Shorten a separate box to leave the apertures open.
    chassis = scene.geom("BASE_LINK_collision")
    chassis.group = 4
    origins_x = []
    for frame, lidar in lidars.items():
        mount = scene.body(lidar["link"])
        site = add_sensor_site(mount, frame, lidar)
        # In the D1 Max URDF, both mount links are direct children of BASE_LINK.
        offset = np.empty(3)
        mujoco.mju_rotVecQuat(offset, site.pos, mount.quat)
        origins_x.append(float(mount.pos[0] + offset[0]))
        if "imu" in lidar:
            imu = lidar["imu"]
            imu_frame = imu.get("frame", frame)
            if imu_frame != frame:
                add_sensor_site(mount, imu_frame, imu)
            elif "xyz_m" in imu or "rpy_rad" in imu:
                raise ValueError(f"{frame} IMU needs a distinct frame for a separate mount pose.")
            scene.add_sensor(
                name=f"{frame}_gyro", type=mujoco.mjtSensor.mjSENS_GYRO,
                objtype=mujoco.mjtObj.mjOBJ_SITE, objname=imu_frame,
            )
            scene.add_sensor(
                name=f"{frame}_accelerometer", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
                objtype=mujoco.mjtObj.mjOBJ_SITE, objname=imu_frame,
            )
    rear_x, front_x = sorted(origins_x)
    occluder_pos, occluder_size = chassis.pos.copy(), chassis.size.copy()
    occluder_pos[0] = (front_x + rear_x) / 2
    occluder_size[0] = (front_x - rear_x) / 2 - 0.001
    scene.body(_BASE_BODY).add_geom(
        name="chassis_lidar_occluder", type=mujoco.mjtGeom.mjGEOM_BOX, group=5,
        pos=occluder_pos, size=occluder_size, density=0, contype=0, conaffinity=0,
    )
    for name, box in boxes.items():
        scene.worldbody.add_geom(
            name=name, type=mujoco.mjtGeom.mjGEOM_BOX, group=0,
            pos=box["center_xyz_m"], size=np.asarray(box["size_xyz_m"], dtype=float) / 2,
        )
    return scene.compile()


def load_trajectory(waypoints, repeat=True):
    """Load finite planar keyframes and check closure when replay repeats."""
    trajectory = np.asarray(waypoints, dtype=float)
    if trajectory.ndim != 2 or trajectory.shape[1] != 4 or not np.isfinite(trajectory).all():
        raise ValueError("Trajectory rows must contain finite time, x, y, and yaw values.")
    times = trajectory[:, 0]
    if not times.size or times[0] != 0 or np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory times must begin at zero and increase strictly.")
    if repeat and (not np.allclose(trajectory[0, 1:3], trajectory[-1, 1:3])
                   or not np.isclose(np.sin((trajectory[-1, 3] - trajectory[0, 3]) / 2), 0.0)):
        raise ValueError("The last pose of a repeating trajectory must match its starting pose.")
    return trajectory


def sample_trajectory(trajectory, elapsed_s, repeat=True):
    """Return planar pose, velocity, and acceleration at elapsed simulation time.

    Each result has X, Y, and yaw components in meters and radians, with time
    derivatives in seconds. Quintic interpolation stops smoothly at each knot.
    """
    times = trajectory[:, 0]
    if len(times) == 1:
        return trajectory[0, 1:], np.zeros(3), np.zeros(3)
    if not repeat and elapsed_s >= times[-1]:
        return trajectory[-1, 1:], np.zeros(3), np.zeros(3)
    phase = elapsed_s % times[-1] if repeat else elapsed_s
    end = np.searchsorted(times, phase, side="right")
    start = end - 1
    duration = times[end] - times[start]
    fraction = (phase - times[start]) / duration
    delta = trajectory[end, 1:] - trajectory[start, 1:]
    position_weight = fraction**3 * (10 - 15 * fraction + 6 * fraction**2)
    velocity_weight = 30 * fraction**2 * (1 - fraction)**2 / duration
    acceleration_weight = 60 * fraction * (1 - fraction) * (1 - 2 * fraction) / duration**2
    return (trajectory[start, 1:] + position_weight * delta,
            velocity_weight * delta, acceleration_weight * delta)


def load_tum_trajectory(path):
    """Interpolate the original TUM position and orientation in the source time domain.

    Vertical displacement is relative to the initial sample, so the caller
    can place it at the D1 Max standing height.
    """
    poses = np.loadtxt(path, ndmin=2)
    if poses.shape[0] < 2 or poses.shape[1] != 8 or not np.isfinite(poses).all():
        raise ValueError("TUM trajectory needs at least two finite [time, x, y, z, qx, qy, qz, qw] rows.")
    times = poses[:, 0] - poses[0, 0]
    if np.any(np.diff(times) <= 0):
        raise ValueError("TUM trajectory timestamps must increase strictly.")
    position = poses[:, 1:4].copy()
    position[:, 2] -= position[0, 2]
    return (CubicSpline(times, position, extrapolate=False),
            RotationSpline(times, Rotation.from_quat(poses[:, 4:8])))


class Simulation(Node):
    """Publish Airy measurements during trajectory replay or manual driving."""

    def __init__(self, model_path, lidar_config, scene_config, acquisition_profile="default"):
        """Build the scene and schedule sensor publications on a shared clock."""
        lidars = lidar_config["lidars"]
        imus = {frame: lidar["imu"] for frame, lidar in lidars.items() if "imu" in lidar}
        manual_config = scene_config.get("manual")
        if "manual" in scene_config and (
            not isinstance(manual_config, dict) or "trajectory" in scene_config or "trajectory_tum" in scene_config
        ):
            raise ValueError("Use a manual settings mapping or a replay trajectory in the scene configuration.")
        self._imu_frames = {frame: imu.get("frame", frame) for frame, imu in imus.items()}
        self._imu_hz = float(lidar_config.get("imu_hz", 200.0)) if imus else 0.0
        self._scan_hz = float((manual_config or {}).get("scan_hz", lidar_config["scan_hz"]))
        self._min_range, self._max_range = map(float, lidar_config["range_m"])
        if not np.isfinite(self._scan_hz) or self._scan_hz <= 0:
            raise ValueError("The scan rate must be finite and positive.")
        if imus and (not np.isfinite(self._imu_hz) or self._imu_hz <= 0):
            raise ValueError("The IMU rate must be finite and positive.")
        if not (0 <= self._min_range < self._max_range < np.inf):
            raise ValueError("The scan range must contain finite, increasing distances.")
        self._acquisition = Acquisition(
            lidar_config.get("acquisition", {}), self._scan_hz, lidars, acquisition_profile,
        )
        repeat = scene_config.get("repeat", "trajectory_tum" not in scene_config)
        self._tum = None
        self._end_ns = None
        if "trajectory_tum" in scene_config:
            if repeat or "trajectory" in scene_config:
                raise ValueError("Choose either single-pass trajectory_tum or trajectory waypoints.")
            self._tum = load_tum_trajectory(scene_config["trajectory_tum"])
            self._end_ns = round(self._tum[0].x[-1] * _NS_PER_SECOND)
        elif manual_config is None:
            trajectory = load_trajectory(scene_config["trajectory"], repeat)
            self._sample_base = partial(sample_trajectory, trajectory, repeat=repeat)
            self._end_ns = None if repeat else round(trajectory[-1, 0] * _NS_PER_SECOND)
        replay_start = 0.0
        if "replay_range_s" in scene_config:
            replay_start, replay_end = map(float, scene_config["replay_range_s"])
            if manual_config is not None or not 0 <= replay_start < replay_end < np.inf:
                raise ValueError("replay_range_s requires automated replay and increasing nonnegative times.")
            end_ns = round(replay_end * _NS_PER_SECOND)
            if self._end_ns is not None and end_ns > self._end_ns:
                raise ValueError("replay_range_s exceeds the trajectory duration.")
            self._end_ns = end_ns
        self._model = load_model(model_path, lidars, scene_config["boxes"], scene_config.get("environment"))
        self._data = mujoco.MjData(self._model)
        base_joint = self._model.joint("floating_base")
        self._base_address = int(base_joint.qposadr[0])
        self._base_dof_address = int(base_joint.dofadr[0])
        standing = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_KEY, "standing")
        if standing < 0:
            raise ValueError("Missing standing keyframe. Run python scripts/d1_max/build_d1_model.py.")
        mujoco.mj_resetDataKeyframe(self._model, self._data, standing)
        self._standing_height = self._data.qpos[self._base_address + 2]
        self._manual = (ManualMotion(self._model, self._data, base_joint, manual_config)
                        if manual_config is not None else None)
        self._move_base(replay_start)

        azimuth, elevation = scan_gen.generate_airy96()
        horizontal = np.cos(elevation)
        self._rays = firing_order(np.column_stack((
            horizontal * np.cos(azimuth), horizontal * np.sin(azimuth), np.sin(elevation),
        )))
        # Preserve the full trajectory and its sampling grid. A clip contains
        # stamps in (start, end] and starts fresh sensor random streams.
        self._scan_index = int(replay_start * self._scan_hz) + 1
        self._imu_index = int(replay_start * self._imu_hz) + 1
        chunks = lidar_config.get("ray_chunks_per_lidar", 4)
        if type(chunks) is not int or not 1 <= chunks <= 16:
            raise ValueError("ray_chunks_per_lidar must be an integer from 1 to 16.")
        # Each simultaneous mj_multiRay call needs independent MuJoCo scratch space.
        batches = self._acquisition.batches(self._rays, chunks)
        self._batches = {frame: [(mujoco.MjData(self._model), group) for group in batches]
                         for frame in lidars}
        self._scan_pool = ThreadPoolExecutor(max_workers=len(lidars) * chunks)
        self._pending_scans = {}

        super().__init__("d1_max_slam_simulation")
        # Reliable readers can replay dense local clouds without transport drops.
        cloud_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self._cloud_publishers = {
            frame: self.create_publisher(PointCloud2, lidar["topic"], cloud_qos)
            for frame, lidar in lidars.items()
        }
        self._imu_publishers = {
            frame: self.create_publisher(Imu, imu["topic"], 100) for frame, imu in imus.items()
        }
        self._clock_publisher = self.create_publisher(
            ClockMessage, "/clock", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._truth_publisher = self.create_publisher(PoseStamped, "d1_max_slam/ground_truth", 10)
        self._tf = StaticTransformBroadcaster(self)
        sensor_frames = dict.fromkeys([*lidars, *self._imu_frames.values()])
        self._tf.sendTransform([self._sensor_transform(lidar_config["base_frame"], frame)
                                for frame in sensor_frames])
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._start_ns = self._steady_clock.now().nanoseconds - round(replay_start * _NS_PER_SECOND)
        publish = self._publish_observations
        if self._manual is None:
            # Give DDS readers time to discover the high-rate IMU publishers
            # before the first scheduled sample, without shifting ROS stamps.
            self._start_ns += _NS_PER_SECOND // 2
        else:
            self.create_subscription(Twist, "/cmd_vel", self._receive_twist,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.get_logger().info("Manual motion enabled. Waiting for /cmd_vel.")
            publish = self._publish_manual_observations
        self._sensor_timer = self.create_timer(
            1 / max(self._scan_hz, self._imu_hz), publish, clock=self._steady_clock,
        )
        rate_description = "target Hz" if self._manual is not None else "Hz simulation time"
        self.get_logger().info(
            f"Publishing {len(lidars)} Airy-96 scans at {self._scan_hz:g} {rate_description} "
            f"with {len(self._rays)} rays per sensor, profile={acquisition_profile}, "
            f"sweep={self._acquisition.duration:g} s, distortion={self._acquisition.distort}."
        )
        if imus:
            self.get_logger().info(f"Publishing {len(imus)} Airy IMUs at {self._imu_hz:g} {rate_description}.")

    def _sensor_transform(self, base_frame, frame):
        """Return the rigid transform from the base frame to the named sensor site."""
        base = self._data.body(_BASE_BODY)
        site = self._data.site(frame)
        base_from_world = base.xmat.reshape(3, 3).T
        position = base_from_world @ (site.xpos - base.xpos)
        rotation = np.empty(4)
        mujoco.mju_mat2Quat(rotation, (base_from_world @ site.xmat.reshape(3, 3)).reshape(-1))

        transform = TransformStamped(header=Header(frame_id=base_frame), child_frame_id=frame)
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = map(float, position)
        quaternion = transform.transform.rotation
        quaternion.w, quaternion.x, quaternion.y, quaternion.z = map(float, rotation)
        return transform

    def _move_base(self, elapsed_s):
        """Apply the selected motion source, then refresh site and geom poses."""
        base_pose = self._data.qpos[self._base_address:self._base_address + 7]
        dofs = slice(self._base_dof_address, self._base_dof_address + 6)
        if self._manual is not None:
            self._manual.advance(elapsed_s)
            if self._acquisition.distort:
                self._acquisition.remember(elapsed_s, base_pose)
        elif self._tum is not None:
            position, rotation = self._tum
            time = min(elapsed_s, position.x[-1])
            base_pose[:3] = position(time)
            base_pose[2] += self._standing_height
            base_pose[3:] = rotation(time).as_quat(scalar_first=True)
            # MuJoCo uses world-frame linear and body-frame angular derivatives for a free joint.
            self._data.qvel[dofs] = (*position(time, 1), *rotation(time, 1))
            self._data.qacc[dofs] = (*position(time, 2), *rotation(time, 2))
        else:
            pose, velocity, acceleration = self._sample_base(elapsed_s)
            base_pose[:2] = pose[:2]
            mujoco.mju_euler2Quat(base_pose[3:], np.array([0.0, 0.0, pose[2]]), "XYZ")
            self._data.qvel[dofs] = (*velocity[:2], 0.0, 0.0, 0.0, velocity[2])
            self._data.qacc[dofs] = (*acceleration[:2], 0.0, 0.0, 0.0, acceleration[2])
        self._data.time = elapsed_s
        mujoco.mj_kinematics(self._model, self._data)

    def _receive_twist(self, message):
        """Update the manual command at its steady-clock receipt time."""
        elapsed_ns = self._steady_clock.now().nanoseconds - self._start_ns
        if not self._manual.set_command(elapsed_ns / _NS_PER_SECOND, message.linear.x,
                                        message.linear.y, message.angular.z):
            self.get_logger().warning("Ignoring a non-finite /cmd_vel command.", throttle_duration_sec=5.0)

    def run_interactive(self, fixed_frame, odometry_topic, save_service):
        """Run the interactive desktop controls on the current simulation."""
        from d1_max_slam.manual_viewer import run_viewer

        run_viewer(self, self._model, self._data, fixed_frame, odometry_topic, save_service)

    def destroy_node(self):
        """Join ray workers before releasing the simulation and ROS resources."""
        self._scan_pool.shutdown()
        return super().destroy_node()

    def _scan_poses(self, samples):
        """Sample past XYZ/WXYZ poses without changing the current simulation or IMU."""
        samples = np.maximum(samples, 0.0)
        if self._manual is not None:
            return self._acquisition.manual_poses(samples)
        if self._tum is not None:
            position, rotation = self._tum
            samples = np.minimum(samples, position.x[-1])
            xyz = position(samples)
            xyz[:, 2] += self._standing_height
            return np.column_stack((xyz, rotation(samples).as_quat(scalar_first=True)))
        poses = np.zeros((len(samples), 7))
        for i, sample in enumerate(samples):
            x, y, yaw = self._sample_base(sample)[0]
            poses[i] = [x, y, self._standing_height, np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        return poses

    def _trace_batch(self, data, frame, group, poses):
        """Trace ranges at the past poses without warping hits into the end frame."""
        if poses is None:
            return self._trace_rays(data, frame, group[0][1])
        hits = []
        for offset, rays in group:
            data.qpos[self._base_address:self._base_address + 7] = poses[offset]
            hits.append(self._trace_rays(data, frame, rays))
        return np.concatenate(hits)

    def _trace_rays(self, data, frame, rays):
        """Trace a contiguous part of a scan at its captured pose, retaining ray order."""
        mujoco.mj_kinematics(self._model, data)
        site = data.site(frame)
        world_rays = np.einsum("ij,kj->ik", rays, site.xmat.reshape(3, 3))
        hit_geom = np.empty(len(rays), dtype=np.int32)
        ranges = np.empty(len(rays))
        mujoco.mj_multiRay(
            self._model, data, site.xpos, world_rays.reshape(-1),
            _RAY_GROUPS, 1, -1, hit_geom, ranges, *_RAY_NORMALS, len(rays), self._max_range,
        )
        ranges[hit_geom < 0] = -1.0
        return ranges

    def _publish_observations(self):
        """Publish every scheduled replay sample in timestamp order."""
        elapsed_ns = self._steady_clock.now().nanoseconds - self._start_ns
        while True:
            scan_ns = round(self._scan_index * _NS_PER_SECOND / self._scan_hz)
            imu_ns = round(self._imu_index * _NS_PER_SECOND / self._imu_hz) if self._imu_publishers else np.inf
            stamp_ns = min(imu_ns, scan_ns)
            if self._end_ns is not None and stamp_ns > self._end_ns:
                self._sensor_timer.cancel()
                self.get_logger().info("Reference route complete.")
                return
            if stamp_ns > elapsed_ns:
                return
            scan_due, imu_due = scan_ns == stamp_ns, imu_ns == stamp_ns
            self._publish_at(stamp_ns, scan_due, imu_due)
            if imu_due:
                self._imu_index += 1
            if scan_due:
                self._scan_index += 1

    def _publish_manual_observations(self):
        """Publish current measurements without delaying commands to catch up on old scans."""
        if self._pending_scans and all(job.done() for jobs in self._pending_scans.values() for job in jobs):
            self._finish_scans()
        elapsed_ns = self._steady_clock.now().nanoseconds - self._start_ns
        scan_index = int(elapsed_ns * self._scan_hz / _NS_PER_SECOND)
        imu_index = int(elapsed_ns * self._imu_hz / _NS_PER_SECOND)
        scan_due = not self._pending_scans and scan_index >= self._scan_index
        imu_due = imu_index >= self._imu_index
        if scan_due or imu_due:
            if scan_due:
                self._scan_index = scan_index + 1
            if imu_due:
                self._imu_index = imu_index + 1
            self._publish_at(elapsed_ns, scan_due, imu_due)

    def _publish_at(self, stamp_ns, scan_due, imu_due):
        """Acquire due sensors from one pose and publish their shared time."""
        self._move_base(stamp_ns / _NS_PER_SECOND)
        stamp = Time(nanoseconds=stamp_ns, clock_type=ClockType.ROS_TIME).to_msg()
        self._clock_publisher.publish(ClockMessage(clock=stamp))
        if imu_due:
            self._publish_imu(stamp)
        if scan_due:
            self._publish_scan(stamp)

    def _publish_imu(self, stamp):
        """Evaluate and publish raw IMU signals from the prescribed kinematics."""
        # mj_forward would replace the replay acceleration with solved dynamics.
        mujoco.mj_comPos(self._model, self._data)
        mujoco.mj_comVel(self._model, self._data)
        mujoco.mj_sensorVel(self._model, self._data)
        if _NEW_SENSOR_API:
            # Refresh body accelerations after directly editing the prescribed state.
            mujoco.mj_rnePostConstraint(self._model, self._data)
        mujoco.mj_sensorAcc(self._model, self._data)
        for frame, publisher in self._imu_publishers.items():
            sample = Imu(header=Header(frame_id=self._imu_frames[frame], stamp=stamp))
            sample.orientation_covariance[0] = -1.0
            angular = sample.angular_velocity
            angular.x, angular.y, angular.z = map(float, self._data.sensor(f"{frame}_gyro").data)
            linear = sample.linear_acceleration
            linear.x, linear.y, linear.z = map(float, self._data.sensor(f"{frame}_accelerometer").data)
            publisher.publish(sample)

    def _publish_scan(self, stamp):
        """Publish synchronously during replay or schedule one synchronized pair in the viewer."""
        base = self._data.body(_BASE_BODY)
        truth = PoseStamped(header=Header(frame_id="world", stamp=stamp))
        position, orientation = truth.pose.position, truth.pose.orientation
        position.x, position.y, position.z = map(float, base.xpos)
        orientation.w, orientation.x, orientation.y, orientation.z = map(float, base.xquat)
        # A single in-flight pair bounds latency when manual driving saturates the CPU.
        self._pending_truth = truth
        for frame, batches in self._batches.items():
            jobs = []
            poses = None
            advance = self._acquisition.advance(frame)
            if self._acquisition.distort:
                offsets = [offset - advance for _, group in batches for offset, _ in group]
                poses = dict(zip(offsets, self._scan_poses(self._data.time + np.asarray(offsets))))
            for data, group in batches:
                data.qpos[:] = self._data.qpos
                data.time = self._data.time
                sectors = [(offset - advance, rays) for offset, rays in group]
                jobs.append(self._scan_pool.submit(self._trace_batch, data, frame, sectors, poses))
            self._pending_scans[frame] = jobs
        if self._manual is None:
            self._finish_scans()

    def _finish_scans(self):
        """Join batches in pattern order and publish both sensors with the same timestamp."""
        for frame, jobs in self._pending_scans.items():
            ranges = np.concatenate([job.result() for job in jobs])
            points = self._acquisition.measure(frame, self._rays, ranges, (self._min_range, self._max_range))
            cloud = point_cloud(points, frame, self._pending_truth.header.stamp)
            self._cloud_publishers[frame].publish(cloud)
        self._truth_publisher.publish(self._pending_truth)
        self._pending_scans.clear()


def main():
    """Load the robot and scene settings, run the ROS node, and release its resources."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path("sim/robots/d1_max/scene.xml"))
    parser.add_argument("--lidar-config", type=Path, default=Path("sim/robots/d1_max/d1_max_lidar.yaml"))
    parser.add_argument("--scene-config", type=Path, default=Path("sim/scenes/d1_max_slam/config.yaml"))
    parser.add_argument("--acquisition-profile", choices=PROFILES, default="default")
    parser.add_argument("--viewer", metavar="FRAME", help="Open the manual viewer using this RViz frame.")
    parser.add_argument("--odometry-topic", help="Watch this topic for estimator readiness.")
    parser.add_argument("--save-service", help="Map export service for the selected estimator.")
    args = parser.parse_args(remove_ros_args()[1:])
    model_path = args.model.expanduser()
    if not model_path.is_file():
        parser.error(f"Model not found at {model_path}. Run python scripts/d1_max/build_d1_model.py first.")

    rclpy.init()
    node = None
    try:
        lidar_config = yaml.safe_load(args.lidar_config.expanduser().read_text(encoding="utf-8"))
        scene_path = args.scene_config.expanduser()
        scene_config = yaml.safe_load(scene_path.read_text(encoding="utf-8"))
        if args.viewer:
            if not args.odometry_topic:
                parser.error("The viewer requires --odometry-topic. Use manual_mapping.launch.py.")
            if "manual" not in scene_config:
                if "trajectory" not in scene_config:
                    parser.error("Choose a manual scene or a scene with planar waypoints.")
                # In the small room only the initial pose is needed for manual driving.
                start = load_trajectory(scene_config.pop("trajectory"), repeat=False)[0, 1:]
                scene_config["manual"] = {"spawn_xy_yaw": start}
        if "environment" in scene_config:
            environment = scene_path.parent / Path(scene_config["environment"]).expanduser()
            if not environment.is_file():
                raise FileNotFoundError(f"Scene geometry not found at {environment}. Build the environment first.")
            scene_config["environment"] = environment
        if "trajectory_tum" in scene_config:
            trajectory = scene_path.parent / Path(scene_config["trajectory_tum"]).expanduser()
            if not trajectory.is_file():
                raise FileNotFoundError(f"TUM trajectory not found at {trajectory}. Download the scene assets first.")
            scene_config["trajectory_tum"] = trajectory
        if args.viewer:
            print(f"Loading D1 Max and {scene_path}. The MuJoCo window will open when ready.", flush=True)
        node = Simulation(model_path, lidar_config, scene_config, args.acquisition_profile)
        if args.viewer:
            node.run_interactive(args.viewer, args.odometry_topic, args.save_service)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (KeyError, OSError, TypeError, ValueError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f"D1 Max SLAM simulation failed. {error}\n")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
