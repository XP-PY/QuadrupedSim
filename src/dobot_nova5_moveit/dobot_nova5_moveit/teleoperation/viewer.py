"""Render measured joints and forward operator input for the selected mode."""

from collections import deque
import argparse
import json
import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from PIL import Image
import glfw
import mujoco as mj
import numpy as np
from OpenGL import GL
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Bool, String, UInt8

from . import JOINTS, panel
from .cartesian import rpy
from .dashboard import BACKEND_LABELS
from .feedback import STALE_S
from .guard import HARDWARE_LIMITS
from .mapping import EXIT, FRAME_IDS, LB, RB, SPEED_LEVELS, SPEED_STEP, GamepadActions, valid_sample
from .singularity import flange_condition, shoulder_distance_mm
from .speed import REQUEST_TOPIC, STATUS_TOPIC, request_qos


def pixels(image):
    """Convert a PIL surface to bottom-up RGB or RGBA for OpenGL."""
    return np.ascontiguousarray(np.asarray(image)[::-1])


def connector(scene, start, end, color, width, kind=mj.mjtGeom.mjGEOM_LINE):
    """Append a line or arrow to this frame's decorative geometry."""
    geom = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                    np.array(color, dtype=np.float32))
    mj.mjv_connector(geom, kind, width, np.array(start), np.array(end))
    scene.ngeom += 1


def display_model(path):
    """Light the render-only robot against the editor's pale ground and horizon."""
    spec = mj.MjSpec.from_file(str(path))
    spec.add_texture(type=mj.mjtTexture.mjTEXTURE_SKYBOX, builtin=mj.mjtBuiltin.mjBUILTIN_FLAT,
                     width=64, height=64, rgb1=[0.94, 0.96, 0.99])
    model = spec.compile()
    model.vis.rgba.fog[:] = (0.94, 0.96, 0.99, 1.)
    model.vis.headlight.ambient[:] = (0.51, 0.53, 0.56)
    model.vis.headlight.diffuse[:] = (0.29, 0.28, 0.27)
    model.vis.headlight.specular[:] = (0.12, 0.12, 0.12)
    model.light_diffuse[0] = (0.38, 0.38, 0.38)
    model.light_specular[0] = (0.14, 0.14, 0.14)
    model.geom("floor").rgba[:] = (0.94, 0.955, 0.975, 1)
    for i in range(1, 7):
        model.geom(f"Link{i}_visual").rgba[:] = (0.68, 0.75, 0.84, 1.)
    model.geom("base_link_visual").rgba[:] = (0.27, 0.36, 0.49, 1.)
    model.geom("Link6_visual").rgba[:] = (0.19, 0.42, 0.85, 1.)
    return model


class Viewer(Node):
    """Read the latest ROS measurements, manage camera input and report focus."""

    def __init__(self, path, window, mirror=False, hardware=None, thresholds=None, backend=None):
        """Create the render-only model and allocate context resources in this window."""
        super().__init__("nova5_feedback_viewer" if mirror else "nova5_viewer")
        self.hardware = hardware
        self.backend = backend
        self.thresholds = thresholds
        self.control_state = "STARTING"
        self.control_time = 0.
        self.mirror = mirror
        self.window = window
        self.mode = hardware or ("feedback" if mirror else "sim")
        self.model = display_model(path)
        if hardware or mirror:
            self.model.jnt_range[:] = HARDWARE_LIMITS
        self.layout = panel.Layout(*glfw.get_framebuffer_size(window), self.mode != "feedback")
        self.speed_drag = False
        self.speed_time = -float("inf")
        self.speed_values = (None, None, None, False)
        self.reference = self.twist_frame = None
        self.gripper = "idle"
        self.device = None
        self.device_time = 0.
        if hardware:
            self.create_subscription(String, "/nova5_hardware/gripper", self._gripper, 1)
        if self.layout.speed_height:
            self.set_speed = self.create_publisher(UInt8, REQUEST_TOPIC, request_qos())
            self.create_subscription(DiagnosticStatus, STATUS_TOPIC, self._speed, 1)
        self.grid = True
        self.dragging = False
        self.hover = None
        self.data = mj.MjData(self.model)
        self.options = mj.MjvOption()
        self.options.geomgroup[3] = 0
        self.options.sitegroup[:] = 0
        self.camera = mj.MjvCamera()
        self.has_feedback = False
        self._home()
        self.scene = mj.MjvScene(self.model, maxgeom=1024)
        self.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
        self.render_context = mj.MjrContext(self.model, mj.mjtFontScale.mjFONTSCALE_100)
        self.trail = deque(maxlen=220)
        self.show_trail = True
        self.panels = {}
        self.overlay_time = 0.
        self.previous = self._cursor()
        self.last_pad = self.last_joint_time = self.last_twist = -float("inf")
        self.lb = self.rb = False
        self.details = {}
        self.shortcuts = GamepadActions()
        self.focused = False
        self.create_subscription(Joy, "/nova5_teleop/joy", self._pad, 5)
        self.state = "STARTING"
        self.twist = np.zeros(6)
        self.last_state = 0.
        if hardware:
            self.create_subscription(String, "/nova5_hardware/state", self._control, 1)
            topic = ("/nova5_hardware/tool_twist" if backend == BACKEND_LABELS["servop"]
                     else "/servo_node/delta_twist_cmds")
            self.create_subscription(TwistStamped, topic, self._command, 1)
        if mirror:
            self.create_subscription(JointState, "/nova5_feedback/joint_states", self._joints, 1)
            self.create_subscription(DiagnosticArray, "/nova5_feedback/status", self._status, 1)
        else:
            self.create_subscription(JointState, "/joint_states", self._joints, 1)
            self.create_subscription(String, "/nova5_teleop/state", self._state, 1)
            self.create_subscription(TwistStamped, "/servo_node/delta_twist_cmds", self._command, 1)
            self.focus = self.create_publisher(Bool, "/nova5_teleop/focus", 1)
        glfw.set_window_focus_callback(window, self._focus)
        glfw.set_scroll_callback(window, self._zoom)
        glfw.set_cursor_pos_callback(window, self._orbit)
        glfw.set_mouse_button_callback(window, self._click)

    def _home(self):
        """Frame the measured arm on first feedback or explicit camera reset."""
        self.view = "自由"
        self.camera.lookat[:] = (0.15, -0.1, 0.25) if self.mirror else (0.21, 0., 0.36)
        self.camera.distance = 1.18 if self.mirror else 1.42
        self.camera.azimuth = 30. if self.mirror else 132.
        self.camera.elevation = -30. if self.mirror else -24.
        if self.mirror and self.has_feedback:
            mj.mj_forward(self.model, self.data)
            points = self.data.xpos
            center = (points.min(axis=0) + points.max(axis=0)) / 2
            radius = np.linalg.norm(points - center, axis=1).max() + 0.14
            self.camera.lookat[:] = center
            self.camera.distance = max(1.18, radius / np.sin(np.deg2rad(self.model.vis.global_.fovy/2)))

    def _focus(self, window, focused):
        """Cancel mouse gestures and notify only the pure simulation of focus changes."""
        self.focused = bool(focused)
        if not focused:
            self.dragging = False
            self.speed_drag = False
            self.shortcuts.reset()
        if not self.mirror:
            self.focus.publish(Bool(data=bool(focused)))

    def _control(self, msg):
        """Show the command gate independently of the physical mode."""
        self.control_state = msg.data
        self.control_time = time.monotonic()

    def _gripper(self, msg):
        """Read device status separately from the arm's trigger preview."""
        try:
            self.device = panel.gripper_readout(json.loads(msg.data))
            self.device_time = time.monotonic()
        except (TypeError, ValueError, KeyError, AttributeError):
            self.device = panel.gripper_readout({})

    def _speed(self, msg):
        """Display confirmed limits from the active controller."""
        values = {item.key: item.value for item in msg.values}
        try:
            percent = int(values["percent"])
            linear, angular = float(values["linear_mm_s"]), float(values["angular_deg_s"])
            if percent not in SPEED_LEVELS or not np.isfinite([linear, angular]).all():
                return
            reference, gripper = values["reference"], values["gripper_intent"]
            if reference not in FRAME_IDS or gripper not in ("idle", "open", "close"):
                return
            self.reference, self.gripper = reference, gripper
            self.speed_values = (percent, linear, angular, values["adjustable"] == "1")
            self.speed_time = time.monotonic()
        except (KeyError, ValueError):
            return

    def _request_speed(self, item, x):
        """Send a bounded preset only while the focused controller accepts changes."""
        percent, _, _, adjustable = self.speed_values
        if (not self.focused or not adjustable or self.lb or self.rb
                or time.monotonic()-self.speed_time > 0.3):
            self.speed_drag = False
            return
        if item == "speed_track":
            percent = self.layout.speed_percent(x)
        else:
            percent += SPEED_STEP if item == "faster" else -SPEED_STEP
        if percent in SPEED_LEVELS:
            self.set_speed.publish(UInt8(data=percent))

    def _toggle_trail(self):
        """Start a new trace when the operator changes its visibility."""
        self.show_trail = not self.show_trail
        self.trail.clear()

    def _cursor(self):
        """Map GLFW logical coordinates to the framebuffer, including scaled displays."""
        x, y = glfw.get_cursor_pos(self.window)
        w, h = glfw.get_window_size(self.window)
        return x*self.layout.width/max(1, w), y*self.layout.height/max(1, h)

    def _click(self, window, button, action, mods):
        """Handle view tools and idle speed selection without issuing motion."""
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        self.dragging = False
        self.speed_drag = False
        if action != glfw.PRESS:
            return
        self.previous = self._cursor()
        item = self.layout.pick(*self.previous)
        if item == "canvas":
            self.dragging = True
        elif item in ("slower", "faster", "speed_track"):
            self.speed_drag = item == "speed_track"
            self._request_speed(item, self.previous[0])
        elif item in ("自由", "home"):
            self._home()
        elif item in ("正视", "侧视", "顶视"):
            self.view = item
            self.camera.azimuth, self.camera.elevation = {
                "正视": (90., -3.), "侧视": (180., -3.), "顶视": (90., -89.9)}[item]
        elif item == "grid":
            self.grid = not self.grid
        elif item == "trail":
            self._toggle_trail()
        elif item in ("plus", "minus"):
            self._zoom(window, 0, 1 if item == "plus" else -1)
        self.overlay_time = 0.

    def _orbit(self, window, x, y):
        """Keep slider drags separate from camera motion."""
        px, py = self.previous
        self.previous = x, y = self._cursor()
        self.hover = self.layout.pick(x, y)
        if self.speed_drag and glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            self._request_speed("speed_track", x)
        if self.dragging and glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
            self.view = "自由"
            self.camera.azimuth -= (x - px) * 0.3
            self.camera.elevation = np.clip(self.camera.elevation - (y - py) * 0.3, -89, -3)

    def _zoom(self, window, x, y):
        """Keep scroll zoom inside a useful viewing distance."""
        if self.layout.pick(*self._cursor()) in (None, "slower", "faster", "speed_track"):
            return
        self.camera.distance = np.clip(self.camera.distance * 0.9**y, 0.45, 4.)

    def _pad(self, msg):
        """Handle display-only shortcuts independently of the hardware controller."""
        stamp = msg.header.stamp
        age = (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        if not 0 <= age < 0.10 or not valid_sample(msg.axes, msg.buttons):
            self.shortcuts.reset()
            self.last_pad = -float("inf")
            return
        self.last_pad = time.monotonic()-age
        self.lb, self.rb = bool(msg.buttons[LB]), bool(msg.buttons[RB])
        action = self.shortcuts.receive(msg.axes, msg.buttons, self.last_pad, self.focused)
        if action == EXIT and not self.hardware:
            glfw.set_window_should_close(self.window, True)
        elif action == "home":
            self._home()
        elif action == "trail":
            self._toggle_trail()

    def _joints(self, msg):
        """Copy positions by name since broadcaster order can change across launches."""
        if (len(msg.name) != 6 or set(msg.name) != set(JOINTS)
                or len(msg.position) != 6 or not np.isfinite(msg.position).all()):
            return
        if self.mirror:
            stamp = msg.header.stamp
            age = (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e9
            if not 0 <= age < STALE_S:
                return
            now = time.monotonic()
            if now - self.last_joint_time > STALE_S:
                self.trail.clear()
            self.last_joint_time = now - age
        else:
            self.last_joint_time = time.monotonic()
        for name, value in zip(msg.name, msg.position):
            self.data.joint(name).qpos[0] = value
        if not self.has_feedback:
            self.has_feedback = True
            if self.mirror:
                self._home()

    def _status(self, msg):
        """Display the controller mode independently of the software command state."""
        if msg.status:
            status = msg.status[0]
            self.details = {item.key: item.value for item in status.values}
            self.state = status.message
            self.last_state = time.monotonic()

    def _state(self, msg):
        """Remember the latest interlock state and clear history at reset."""
        self.state = msg.data
        self.last_state = time.monotonic()
        if self.state == "RESETTING":
            self.trail.clear()

    def _command(self, msg):
        """Express commanded velocities in millimeters and degrees per second."""
        self.last_twist = time.monotonic()
        self.twist_frame = msg.header.frame_id
        v, w = msg.twist.linear, msg.twist.angular
        self.twist[:3] = np.array([v.x, v.y, v.z]) * 1000
        self.twist[3:] = np.degrees([w.x, w.y, w.z])

    def _geometry(self, point):
        """Draw the metric grid and measured TCP trajectory in the scene."""
        if self.grid:
            for i in range(-30, 31):
                color = (0.67, 0.74, 0.83, 1.) if i % 5 == 0 else (0.81, 0.86, 0.92, 1.)
                for dim in (0, 1):
                    a, b = [-3., -3., 0.001], [3., 3., 0.001]
                    a[dim] = b[dim] = i * 0.1
                    connector(self.scene, a, b, color, 1.)
        if self.show_trail:
            if self.trail and np.linalg.norm(point - self.trail[-1]) > 0.05:
                self.trail.clear()
            if not self.trail or np.linalg.norm(point - self.trail[-1]) > 0.002:
                self.trail.append(point.copy())
            for a, b in zip(self.trail, list(self.trail)[1:]):
                connector(self.scene, a, b, (0.13, 0.39, 0.92, 0.85), 3.)

    def _tcp_axes(self, reference):
        """Project the selected axes over the wrist so the arm cannot hide them."""
        ui = self.layout
        flange = self.data.body("Link6")
        rotation = np.eye(3) if reference == "BASE" else flange.xmat.reshape(3, 3)
        camera = mj.mjv_averageCamera(*self.scene.camera)
        right = np.cross(camera.forward, camera.up)
        points = flange.xpos - camera.pos + np.vstack((np.zeros(3), .12 * rotation.T))
        depth = points @ camera.forward
        if min(depth) <= camera.frustum_near:
            return None
        scale = ui.scene * camera.frustum_near / (camera.frustum_top - camera.frustum_bottom)
        xy = points @ np.stack((right, -camera.up)).T * (scale / depth[:, None])
        # Only the symmetric perspective camera of this viewer is used.
        xy += (ui.center / 2, ui.scene / 2)
        x, y = np.rint(xy[0]).astype(int)
        if not (0 <= x < ui.center and 0 <= y < ui.scene):
            return None
        image = panel.tcp_axes(xy[1:] - xy[0])
        return (ui.left + x - image.width//2, ui.header + ui.title + y - image.height//2), image

    def _instruments(self, pose):
        """Refresh readouts at 15 Hz and overlay the viewport with camera controls."""
        now = time.monotonic()
        ui = self.layout
        if now >= self.overlay_time:
            self.overlay_time = now + 1/15
            age = now-self.last_joint_time
            fresh = age < STALE_S and now-self.last_state < 0.5
            controller = "未知"
            if not self.has_feedback:
                state = "WAIT FEEDBACK"
            elif not fresh or (self.mirror and not self.details):
                state = "STALE / FROZEN"
            elif self.mirror:
                controller = self.state
                state = "READ ONLY"
                if self.hardware:
                    state = self.control_state if now-self.control_time < 0.3 else "WAIT CONTROL"
            else:
                state = self.state
            pad = now-self.last_pad < 0.15
            reference = self.reference if now-self.speed_time < .3 else None
            device = self.device
            if device and now-self.device_time > .4:
                device = panel.gripper_readout({})
            gripper = self.gripper if pad and self.lb and reference else "idle"
            # An idle hardware node publishes no periodic twists. Only retain a
            # zero readout while its state heartbeat explicitly confirms idle.
            idle = self.hardware and state in ("READY", "RELEASE LB", "ADJUST POSE", "MENU+A TO ARM")
            twist = self.twist if fresh and (now-self.last_twist < 0.25 or (idle and not self.twist.any())) else None
            if twist is not None and twist.any() and self.twist_frame != FRAME_IDS.get(reference):
                twist = None
            angles = self.data.qpos if self.has_feedback else None
            assessment = None
            alarm = (fresh and self.mirror and
                     (self.details.get("error") == "1" or self.details.get("mode") == "9"))
            if alarm:
                enabled = self.details.get("enabled") == "1"
                controller = "报警 · 已使能" if enabled else "报警 · 未使能"
            if self.hardware and fresh and self.details and pose is not None and not alarm:
                assessment = panel.pose_readout(
                    flange_condition(self.model, self.data), self.thresholds, angles,
                    shoulder_distance_mm(self.data))
            title = (panel.alarm_title(ui.center, ui.title, self.details.get("alarm"), state, enabled)
                     if alarm and self.hardware == "live"
                     else panel.scene_title(ui.center, ui.title, self.mode, assessment))
            surfaces = {
                (0, 0): panel.header(ui.width, ui.header, self.mode, controller, self.backend, reference),
                (0, ui.header): panel.controls(ui.left, ui.body, self.mode, pad,
                                               pad and self.lb, pad and self.rb, gripper, device, reference),
                (ui.left, ui.header): title,
                (ui.width-ui.right, ui.header): panel.readings(
                    ui.right, ui.body, ui.title, pose, angles, self.model.jnt_range,
                    twist, self.mode == "feedback", reference),
                (0, ui.height-ui.footer): panel.footer(ui, self.mode, state, self.details, age),
            }
            top = ui.header+ui.title
            if pose is not None and fresh and (reference or self.mode == "feedback"):
                axes = self._tcp_axes(reference)
                if axes:
                    # Draw the axes first so controls and side panels cover clipped ends.
                    surfaces = {axes[0]: axes[1], **surfaces}
            if ui.speed_height:
                speed = self.speed_values if fresh and now-self.speed_time < .3 else (
                    None, None, None, False)
                surfaces[ui.left, ui.speed_top] = panel.speed_bar(
                    ui.center, ui.speed_height, *speed, self.hover)
            active = (self.view, "grid" if self.grid else "", "trail" if self.show_trail else "")
            for group, (x, y, items, width, height) in ui.buttons.items():
                surfaces[ui.left+x, top+y] = panel.toolbar(
                    group, items, width, height, active, self.hover)
            badge = panel.status("HOLD MENU+B" if self.shortcuts.hold == EXIT and
                                 now-self.last_pad < 0.1 and fresh else state)
            surfaces[ui.left+(ui.center-badge.width)//2, top+ui.scene-88] = badge
            surfaces[ui.left+10, top+ui.scene-119] = panel.compass(
                self.camera.azimuth, self.camera.elevation)
            hint = Image.new("RGBA", (ui.center, 36))
            panel.label(hint, 17, 17, "基座坐标系", panel.MUTED, 11)
            guide = "拖动旋转  ·  滚轮缩放  ·  R3 恢复视角  ·  Y 轨迹"
            if state == "BACKDRIVE" and assessment:
                guide = "示教参考  ·  调整腕部与大臂，观察条件数是否下降"
            elif state == "ADJUST POSE":
                guide = "松开 LB  ·  请按现场示教流程调整姿态"
            panel.label(hint, ui.center-17, 17, guide, panel.MUTED, 11, align="right")
            surfaces[ui.left, top+ui.scene-36] = hint
            self.panels = {pos: pixels(img) for pos, img in surfaces.items()}
        GL.glPushAttrib(GL.GL_ENABLE_BIT | GL.GL_COLOR_BUFFER_BIT | GL.GL_CURRENT_BIT)
        GL.glPushClientAttrib(GL.GL_CLIENT_PIXEL_STORE_BIT)
        GL.glDisable(GL.GL_DEPTH_TEST)
        GL.glDisable(GL.GL_SCISSOR_TEST)
        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
        GL.glPixelStorei(GL.GL_UNPACK_ALIGNMENT, 1)
        for (x, y), data in self.panels.items():
            h, w, channels = data.shape
            GL.glWindowPos2i(x, ui.height-y-h)
            GL.glDrawPixels(w, h, GL.GL_RGBA if channels == 4 else GL.GL_RGB, GL.GL_UNSIGNED_BYTE, data)
        GL.glPopClientAttrib()
        GL.glPopAttrib()

    def run(self):
        """Pump the latest samples each frame and expire motion when hidden."""
        while rclpy.ok() and not glfw.window_should_close(self.window):
            start = time.monotonic()
            glfw.poll_events()
            width, height = glfw.get_framebuffer_size(self.window)
            visible = width >= 960 and height >= 680 and not glfw.get_window_attrib(
                self.window, glfw.ICONIFIED)
            for _ in range(8):
                rclpy.spin_once(self, timeout_sec=0.)
            self._focus(self.window, visible and glfw.get_window_attrib(self.window, glfw.FOCUSED))
            if visible:
                if (width, height) != (self.layout.width, self.layout.height):
                    self.layout = panel.Layout(width, height, self.mode != "feedback")
                    self.speed_drag = False
                    self.overlay_time = 0.
                ui = self.layout
                pose = None
                if self.has_feedback:
                    mj.mj_forward(self.model, self.data)
                    flange = self.data.body("Link6")
                    point, rotation = flange.xpos, flange.xmat.reshape(3, 3)
                    pose = np.r_[point*1000, rpy(rotation)]
                    mj.mjv_updateScene(self.model, self.data, self.options, None, self.camera,
                                       mj.mjtCatBit.mjCAT_ALL, self.scene)
                    self._geometry(point)
                    rect = mj.MjrRect(ui.left, ui.footer+ui.speed_height, ui.center, ui.scene)
                    mj.mjr_render(rect, self.scene, self.render_context)
                else:
                    GL.glClearColor(0.94, 0.96, 0.99, 1.)
                    GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)
                self._instruments(pose)
                glfw.swap_buffers(self.window)
            time.sleep(max(0., 1/40 - (time.monotonic() - start)))


def main():
    """Open the selected dashboard and release GLFW and ROS resources on exit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", help="Path to the bare Nova 5 MJCF scene.")
    parser.add_argument("--singularity-thresholds", type=float, nargs=3, metavar=("LOW", "HIGH", "STOP"),
                        help="Show a pose warning using the configured Servo condition numbers.")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--hardware", choices=("preview", "live"), help="Hardware teleoperation window.")
    modes.add_argument("--feedback", action="store_true", help="Observe the hardware feedback topic only.")
    parser.add_argument("--backend", choices=BACKEND_LABELS, default="servop",
                        help="Display the selected hardware command interface.")
    args = parser.parse_args()
    if not glfw.init():
        raise RuntimeError("GLFW initialization failed. Check DISPLAY.")
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        mode = args.hardware or ("feedback" if args.feedback else "sim")
        label = panel.MODES[mode][0]
        backend = BACKEND_LABELS[args.backend] if args.hardware else None
        if backend:
            label += f" | {backend}"
        glfw.window_hint(glfw.SAMPLES, 4)
        window = glfw.create_window(1440, 800, f"Nova 5 | {label}", None, None)
        if not window:
            raise RuntimeError("Could not create the simulation window.")
        glfw.set_window_size_limits(window, 960, 680, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        node = Viewer(args.scene, window, mirror=bool(args.feedback or args.hardware),
                      hardware=args.hardware, thresholds=args.singularity_thresholds, backend=backend)
        try:
            node.run()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.render_context.free()
            node.destroy_node()
    finally:
        glfw.terminate()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
