"""Publish reusable snapshots of the current pipeline's intermediate results."""

import numpy as np
from builtin_interfaces.msg import Time
from PIL import Image as Canvas, ImageDraw, ImageFont
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from visual_grasping.planning_execution.planner import ros_pose
from visual_grasping.tool_geometry import pad_center


def cloud(frame, points):
    """Encode XYZ meters as a compact unorganized ROS point cloud."""
    xyz = np.ascontiguousarray(points, dtype="<f4")
    return PointCloud2(
        header=Header(frame_id=frame), height=1, width=len(xyz),
        fields=[PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                for i, axis in enumerate("xyz")],
        point_step=12, row_step=12 * len(xyz), is_dense=True, data=xyz.tobytes(),
    )


def gripper_marker(grasp, tool, index, *, selected=False):
    """Draw the open pads and palm in the candidate's TCP frame, in meters."""
    marker = Marker(
        header=Header(frame_id=grasp.frame), ns="selected" if selected else "proposals",
        id=index, type=Marker.LINE_LIST, action=Marker.ADD, pose=ros_pose(grasp.pose),
    )
    score = float(np.clip(grasp.score, 0.0, 1.0))
    marker.color = (ColorRGBA(r=1.0, g=0.95, b=0.1, a=1.0) if selected else
                    ColorRGBA(r=1.0 - score, g=score, b=0.85, a=0.75))
    marker.scale.x = 0.006 if selected else 0.002
    gap = tool["max_gap_m"] if grasp.opening_m is None else grasp.opening_m
    x = (gap + tool["finger_width_m"]) / 2
    z = float(pad_center(tool, gap)[2] - tool["mount_tcp_m"][2])
    back, tip = z - tool["finger_depth_m"] / 2, z + tool["finger_depth_m"] / 2
    marker.points = [Point(x=float(u), z=float(v)) for u, v in (
        (-x, tip), (-x, back), (-x, back), (x, back), (x, back), (x, tip),
        (0, back), (0, -tool["flange_to_tcp_m"][2]),
    )]
    return marker


class Visualization:
    """Keep observation-time diagnostics available while the arm moves."""

    def __init__(self, node, settings, tool):
        """Create diagnostic publishers on the long-lived task manager node."""
        self.tool = tool
        self.options = settings["visualization"]
        self.frame = settings["pipeline"]["planning_frame"]
        self.messages = {}
        self.publishers = {}
        for name, message in (
            ("status", String), ("segmentation", Image), ("preview", Image),
            ("scene_points", PointCloud2), ("target_points", PointCloud2),
            ("grasp_candidates", MarkerArray), ("selected_grasp", Marker),
            ("collision_boxes", MarkerArray),
        ):
            self.publishers[name] = node.create_publisher(message, f"/visual_grasping/{name}", 1)
        # RViz can subscribe after a fast preview has finished.
        node.create_timer(1.0, self.refresh)
        self.font = ImageFont.truetype("DejaVuSans-Bold.ttf", 38)
        self.snapshot = None
        self.caption = ""

    def _send(self, name, message):
        """Replace the retained snapshot and publish it immediately."""
        self.messages[name] = message
        self.publishers[name].publish(message)

    def refresh(self):
        """Repeat the latest immutable messages for late or re-enabled displays."""
        for name, message in self.messages.copy().items():
            if self.publishers[name].get_subscription_count():
                self.publishers[name].publish(message)

    def status(self, text):
        """Show the active target and stage even before the first observation."""
        self._send("status", String(data=text))
        self.caption = text
        self._preview()

    def _preview(self):
        """Compose a separate RViz status card without annotating the aligned mask image."""
        if not self.options["segmentation"]:
            return
        canvas = Canvas.new("RGB", (640, 480), "#141f2b")
        draw = ImageDraw.Draw(canvas)
        if self.snapshot is None:
            for index, (key, action) in enumerate(zip("PGNR", ("Preview", "Grasp", "Next target", "Reset"))):
                y = 108 + 84 * index
                draw.text((36, y), f"Ctrl + {key}", fill="#8cd1ff", font=self.font)
                draw.text((268, y), action, fill="#e0edf7", font=self.font)
        else:
            canvas.paste(self.snapshot, (40, 60))
        width = self.font.getlength(self.caption)
        font = self.font if width < 610 else self.font.font_variant(size=max(14, int(38 * 610 / width)))
        draw.text((18, 5), self.caption, fill="#77efc2", font=font)
        self._send("preview", Image(height=480, width=640, encoding="rgb8",
                                    step=1920, data=canvas.tobytes()))

    def clear(self):
        """Clear the previous target and pose previews on reset or target change."""
        self.snapshot = None
        self._preview()
        for name in ("grasp_candidates", "collision_boxes", "selected_grasp"):
            if name in self.messages:
                delete = Marker(header=Header(frame_id=self.frame), action=Marker.DELETEALL)
                self._send(name, delete if name == "selected_grasp" else MarkerArray(markers=[delete]))
        for name in ("scene_points", "target_points"):
            if name in self.messages:
                self._send(name, cloud(self.frame, np.empty((0, 3))))
        previous = self.messages.get("segmentation")
        if previous:
            self._send("segmentation", Image(
                header=previous.header, height=previous.height, width=previous.width,
                encoding="rgb8", step=previous.step, data=bytes(previous.height * previous.step),
            ))

    def perception(self, observation, mask, obstacles):
        """Publish the selected pixels, target and scene points, and obstacle boxes."""
        if self.options["segmentation"]:
            pixels = np.zeros_like(observation.valid_depth_mask)
            pixels[observation.valid_depth_mask] = mask
            rgb = observation.rgb.copy()
            rgb[pixels] = rgb[pixels] // 2 + np.array([0, 126, 90], dtype=np.uint8)
            self.snapshot = Canvas.fromarray(rgb).resize((560, 420))
            self._preview()
            height, width = pixels.shape
            seconds, nanos = divmod(observation.stamp_ns, 1_000_000_000)
            header = Header(frame_id=observation.frame, stamp=Time(sec=seconds, nanosec=nanos))
            self._send("segmentation", Image(
                header=header, width=width, height=height,
                encoding="rgb8", step=width * 3, data=rgb.tobytes(),
            ))
        if self.options["pointcloud"]:
            points = observation.scene_points_m
            self._send("scene_points", cloud(self.frame, points[::8]))
            self._send("target_points", cloud(self.frame, points[mask]))
        if self.options["collision_boxes"]:
            boxes = []
            for i, (center, size) in enumerate(obstacles):
                box = Marker(header=Header(frame_id=self.frame), id=i, type=Marker.CUBE)
                box.pose.orientation.w = 1.0
                box.pose.position.x, box.pose.position.y, box.pose.position.z = map(float, center)
                box.scale.x, box.scale.y, box.scale.z = map(float, size)
                box.color = ColorRGBA(r=1.0, g=0.42, b=0.08, a=0.5)
                boxes.append(box)
            self._send("collision_boxes", MarkerArray(markers=boxes))

    def candidates(self, candidates):
        """Show up to eight top-scoring suggestions to avoid obscuring the object."""
        if self.options["grasp_candidates"]:
            ranked = sorted(candidates, key=lambda g: g.score, reverse=True)
            self._send("grasp_candidates", MarkerArray(markers=[
                gripper_marker(grasp, self.tool, i) for i, grasp in enumerate(ranked[:8])
            ]))

    def selected(self, candidate):
        """Highlight the adjusted pose that passed the full motion checks."""
        self._send("selected_grasp", gripper_marker(candidate, self.tool, 0, selected=True))
