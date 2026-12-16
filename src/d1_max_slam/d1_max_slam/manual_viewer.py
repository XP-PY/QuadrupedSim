"""Render the D1 Max scene and handle manual controls in the MuJoCo window."""

from concurrent.futures import ThreadPoolExecutor
from copy import copy
from functools import partial
from math import atan2, degrees, radians, tan
from time import monotonic, sleep

from geometry_msgs.msg import TransformStamped, Twist
import glfw
import mujoco as mj
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


class Controls:
    """Send velocity commands and track the selected estimator's startup and export."""

    def __init__(self, node, fixed_frame, odometry_topic, save_service):
        """Connect to the running launch session without starting the estimator."""
        self._logger = node.get_logger()
        self._velocity = node.create_publisher(Twist, "/cmd_vel", 1)
        self._start = node.create_client(Trigger, "/d1_max_slam/start_mapping")
        self._save = node.create_client(Trigger, save_service) if save_service else None
        # Keep the stationary preview frame private to RViz. No preview or truth enters /tf.
        self._view_tf = node.create_publisher(TFMessage, "/d1_max_slam/view_tf", 10)
        self._preview = TransformStamped(child_frame_id="base_link")
        self._preview.header.frame_id = fixed_frame
        self._preview.transform.rotation.w = 1.0
        node.create_subscription(Odometry, odometry_topic, self._on_pose, qos_profile_sensor_data)
        self._driving = False
        self._pending = None
        self._active = False
        self.overview = False
        self.distance = 8.0
        self.status = "M  Start mapping" if self._save else "M  Start odometry"

    def preview(self, time_s):
        """Keep raw scans centered on the robot until the estimator takes over."""
        if not self._active:
            self._preview.header.stamp = Time(seconds=time_s).to_msg()
            self._view_tf.publish(TFMessage(transforms=[self._preview]))

    def _on_pose(self, message):
        """Drive the RViz camera from the actual estimate once poses arrive."""
        transform = TransformStamped(header=message.header, child_frame_id=message.child_frame_id)
        position = message.pose.pose.position
        offset = transform.transform.translation
        offset.x, offset.y, offset.z = position.x, position.y, position.z
        transform.transform.rotation = message.pose.pose.orientation
        self._view_tf.publish(TFMessage(transforms=[transform]))
        if not self._active:
            self._active = True
            self.status = "Mapping   |   P  Save map" if self._save else "Odometry active"
            self._logger.info(self.status)

    def _request(self, client, message):
        """Issue a nonblocking request and show its progress in the viewer."""
        if self._pending is not None:
            return
        if not client.service_is_ready():
            self.status = "Service unavailable. Try again in a moment."
            return
        self.status = message
        self._pending = client.call_async(Trigger.Request())
        self._pending.add_done_callback(partial(self._on_response, client is self._save))

    def _on_response(self, saving, future):
        """Report start or export results and allow another request."""
        self._pending = None
        response = future.result()
        self._logger.info(response.message)
        if not response.success:
            self.status = "Request failed. See terminal."
        elif saving:
            self.status = "Map saved   |   P  Save again"
        elif not self._active:
            self.status = response.message

    def on_key(self, window, key, _scancode, action, _mods):
        """Handle single presses separately from continuous driving commands."""
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif key == glfw.KEY_V:
            self.overview = not self.overview
        elif key == glfw.KEY_M and not self._active:
            self._request(self._start, "Starting...")
        elif key == glfw.KEY_P and self._save and self._active:
            self._request(self._save, "Saving map...")

    def on_scroll(self, _window, _dx, dy):
        """Adjust the follow camera distance while leaving the overview fitted."""
        self.distance = float(np.clip(self.distance * 0.88**dy, 2.0, 25.0))

    def drive(self, window):
        """Stream commands while keys are held and send one stop on release or focus loss."""
        def pressed(*keys):
            """Return one for a held movement key in the focused window."""
            return int(glfw.get_window_attrib(window, glfw.FOCUSED)
                       and any(glfw.get_key(window, key) == glfw.PRESS for key in keys))

        forward = pressed(glfw.KEY_W, glfw.KEY_UP) - pressed(glfw.KEY_S, glfw.KEY_DOWN)
        left = pressed(glfw.KEY_Q) - pressed(glfw.KEY_E)
        turn = pressed(glfw.KEY_A, glfw.KEY_LEFT) - pressed(glfw.KEY_D, glfw.KEY_RIGHT)
        moving = bool(forward or left or turn)
        if moving or self._driving:
            twist = Twist()
            twist.linear.x, twist.linear.y = 0.5 * forward, 0.5 * left
            twist.angular.z = 0.65 * turn
            self._velocity.publish(twist)
        self._driving = moving


class SceneView:
    """Display a heading-up chase camera or a north-up overview of the scene."""

    def __init__(self, model, data):
        """Prepare display-only geometry and compute the bounds of the room."""
        self.model = copy(model)
        # Headlight and world lighting add together in MuJoCo's top-down views.
        self.model.vis.headlight.ambient[:] = 0.25
        self.model.vis.headlight.diffuse[:] = 0.32
        self.model.light_diffuse[:] *= 0.46
        self.model.light_castshadow[:] = False
        self.pose = data.qpos.copy()
        self.data = mj.MjData(self.model)
        self.base = self.data.body("BASE_LINK")
        self.camera = mj.MjvCamera()
        self.scene = mj.MjvScene(self.model, maxgeom=model.ngeom + 32)
        self.options = mj.MjvOption()
        self.options.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        self.options.sitegroup[:] = 0
        # Hide the roof and overhead fittings only in the visual model.
        fixed = (model.geom_bodyid == 0) & (model.geom_group == 0)
        # Reuse the checker texture as a motion cue on large, bare floors.
        floor = fixed & (model.geom_pos[:, 2] < 0)
        if floor.any():
            self.model.geom_matid[floor] = self.model.mat("ground_material").id
        self.model.mat_reflectance[:] = 0
        self.model.geom_group[fixed & (model.geom_pos[:, 2] >= 2.4)] = 2
        walls = fixed & (model.geom_pos[:, 2] > 0)
        positions, sizes = model.geom_pos[walls, :2], model.geom_size[walls, :2]
        if len(positions):
            low, high = (positions - sizes).min(axis=0), (positions + sizes).max(axis=0)
            self.center, self.extent = (low + high) / 2, high - low
        else:
            self.center, self.extent = data.body("BASE_LINK").xpos[:2].copy(), np.array([10.0, 10.0])

    def _heading(self, overview, height):
        """Draw an arrow above the base so the robot stays visible from a distance."""
        arrow = self.scene.geoms[self.scene.ngeom]
        self.scene.ngeom += 1
        kind = mj.mjtGeom.mjGEOM_ARROW
        mj.mjv_initGeom(arrow, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.array([0.0, 0.9, 1.0, 1.0], dtype=np.float32))
        direction = self.base.xmat.reshape(3, 3)[:, 0]
        scale = self.camera.distance / 5
        start = self.base.xpos + [0.0, 0.0, 2.6 if overview else 0.45]
        if overview:
            # Center the marker on the actual position even in the small inset.
            scale *= max(0.65, 360 / height)
            start -= 0.2 * scale * direction
        else:
            start += 0.4 * direction
        mj.mjv_connector(arrow, kind, 0.032 * scale, start, start + 0.4 * scale * direction)

    def _render(self, viewport, context, overview, yaw, distance):
        """Render the follow view or fit the entire room to the given viewport."""
        if overview:
            self.camera.lookat[:] = (*self.center, 0.0)
            self.camera.azimuth, self.camera.elevation = 90.0, -89.9
            span = max(self.extent[0] * viewport.height / viewport.width, self.extent[1])
            self.camera.distance = 3.0 + 0.56 * span / tan(radians(self.model.vis.global_.fovy / 2))
            self.model.vis.map.zfar = max(50.0, 2 * self.camera.distance / self.model.stat.extent)
        else:
            self.camera.lookat[:] = self.base.xpos
            self.camera.azimuth, self.camera.elevation = yaw, -70.0
            self.camera.distance = distance
        # The heading marker replaces the CAD meshes at the scale of a floor plan.
        self.options.geomgroup[1] = int(not overview)
        mj.mjv_updateScene(self.model, self.data, self.options, None, self.camera,
                           mj.mjtCatBit.mjCAT_ALL, self.scene)
        self._heading(overview, viewport.height)
        mj.mjr_render(viewport, self.scene, context)

    def draw(self, window, context, controls):
        """Render the latest complete pose with an overview inset and control hints."""
        width, height = glfw.get_framebuffer_size(window)
        if width < 2 or height < 2:
            return
        self.data.qpos[:] = self.pose
        mj.mj_kinematics(self.model, self.data)
        mj.mj_camlight(self.model, self.data)
        x, y, _ = self.base.xpos
        yaw = degrees(atan2(self.base.xmat[3], self.base.xmat[0]))
        viewport = mj.MjrRect(0, 0, width, height)
        self._render(viewport, context, controls.overview, yaw, controls.distance)
        if not controls.overview and width >= 640 and height >= 360:
            w, h = width // 3, min(height // 3, width // 5)
            mj.mjr_rectangle(mj.MjrRect(width - w - 13, height - h - 13, w + 2, h + 2), 0.7, 0.8, 0.9, 1)
            self._render(mj.MjrRect(width - w - 12, height - h - 12, w, h), context, True, yaw, 0)
        mj.mjr_overlay(mj.mjtFont.mjFONT_SHADOW, mj.mjtGridPos.mjGRID_TOPLEFT, viewport,
                       f"{controls.status}\nX {x:.2f} m   Y {y:.2f} m   Yaw {yaw:.0f} deg", "", context)
        mj.mjr_overlay(mj.mjtFont.mjFONT_SHADOW, mj.mjtGridPos.mjGRID_BOTTOMLEFT, viewport,
                       "WASD / Arrows  Drive    Q/E  Strafe    V  View    Scroll  Zoom    Esc  Exit", "", context)
        glfw.swap_buffers(window)


def run_viewer(node, model, data, fixed_frame, odometry_topic, save_service):
    """Keep GLFW on the main thread and stop the ROS worker before freeing the view."""
    if not glfw.init():
        raise RuntimeError("GLFW could not open a graphical desktop.")
    window = context = None
    try:
        screen = glfw.get_video_mode(glfw.get_primary_monitor()).size
        window = glfw.create_window(min(930, screen.width // 2 - 25), min(800, screen.height - 120),
                                    "D1 Max | MuJoCo", None, None)
        if not window:
            raise RuntimeError("Could not create the MuJoCo window.")
        glfw.set_window_pos(window, 15, 60)
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        controls = Controls(node, fixed_frame, odometry_topic, save_service)
        glfw.set_key_callback(window, controls.on_key)
        glfw.set_scroll_callback(window, controls.on_scroll)
        view = SceneView(model, data)
        context = mj.MjrContext(view.model, mj.mjtFontScale.mjFONTSCALE_150)

        def snapshot():
            """Hand off a complete pose without sharing mutable MuJoCo state."""
            view.pose = data.qpos.copy()
            controls.preview(data.time)

        node.create_timer(1 / 30, snapshot)
        # Rendering complex CAD meshes must not block the IMU or velocity callbacks.
        with ThreadPoolExecutor(max_workers=1) as pool:
            executor = SingleThreadedExecutor()
            try:
                executor.add_node(node)
                spinning = pool.submit(executor.spin)
                while rclpy.ok() and not glfw.window_should_close(window) and not spinning.done():
                    start = monotonic()
                    glfw.poll_events()
                    controls.drive(window)
                    view.draw(window, context, controls)
                    sleep(max(0, 1 / 30 - (monotonic() - start)))
                if spinning.done():
                    spinning.result()
            finally:
                # Humble lacks the executor context manager. Stop spin before joining the pool.
                executor.shutdown()
    finally:
        if context is not None:
            context.free()
        if window:
            glfw.destroy_window(window)
        glfw.terminate()
