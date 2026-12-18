"""Record read-only motor and SLAM telemetry in a single rosbag2 trial."""

from collections import deque
from functools import partial
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import threading
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from inspect_motor_bag import ECHO, JOINT_TYPE, STATE, inspect_all, write_notes


SENSOR = "/joint_shm_controller/joint_sensor"
MC_STATE = "/robot_control_server/mc_state"
BATTERY = "/battery_controller/battery_all"
BATTERY_TYPE = "sensor_msgs/msg/BatteryState"
BASE_TOPICS = {
    ECHO: JOINT_TYPE, STATE: JOINT_TYPE,
    SENSOR: "robot_common_interface/msg/JointSensor",
    MC_STATE: "robot_common_interface/msg/ControlServerMcState",
    "/imu_shm_publisher/imu_central": "sensor_msgs/msg/Imu",
    "/odom/mc_odom": "nav_msgs/msg/Odometry", BATTERY: BATTERY_TYPE,
    "/front_lidar": "sensor_msgs/msg/PointCloud2", "/rear_lidar": "sensor_msgs/msg/PointCloud2",
    "/front_lidar/imu": "sensor_msgs/msg/Imu", "/rear_lidar/imu": "sensor_msgs/msg/Imu",
    "/tf": "tf2_msgs/msg/TFMessage", "/tf_static": "tf2_msgs/msg/TFMessage",
}
RESERVE = 4 * 1024**3
ACTIONS = ("静止", "起步", "直行", "左转", "右转", "减速", "停车", "其他")


def interfaces():
    """Cache local vendor message definitions before any recording starts."""
    definitions = {}
    for topic in (SENSOR, MC_STATE):
        result = subprocess.run(["ros2", "interface", "show", BASE_TOPICS[topic]],
                                text=True, capture_output=True, check=False)
        if result.returncode == 0:
            definitions[topic] = result.stdout
    return definitions


def conditions(form):
    """Validate operator notes without inventing unobserved trial conditions."""
    result = {}
    for name in ("control_source", "motion_mode", "surface", "quality_notes", "firmware"):
        value = form.get(name, "")
        if not isinstance(value, str) or len(value) > 500:
            raise ValueError("Invalid trial details.")
        result[name] = value.strip() or None
    payload = form.get("extra_payload_kg")
    result["extra_payload_kg"] = None if payload in (None, "") else float(payload)
    if result["extra_payload_kg"] is not None and not 0 <= result["extra_payload_kg"] < float("inf"):
        raise ValueError("Payload must be a finite nonnegative mass.")
    return result


class MotorCapture:
    """Keep one recorder alive independently of phone connections and mapping sessions."""

    def __init__(self, node, directory, references=()):
        """Attach read-only probes and prepare an independent data root."""
        self.node = node
        self.root = directory
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.definitions = interfaces()
        self.references = references
        self.lock = threading.RLock()
        self.activity = {ECHO: deque(maxlen=250), STATE: deque(maxlen=250)}
        self.names = {}
        self.subscriptions = []
        self.last_view = 0.0
        self.node.create_timer(0.5, self.update_probes)
        self.proc = None
        self.trial = None
        self.phase = "idle"
        self.result = None
        self.reason = None
        self.notes = {}
        self.started = None
        self.worker = None

    def update_probes(self):
        """Avoid continuously decoding 400 messages per second when nobody is watching."""
        active = time.monotonic() - self.last_view < 8
        if active and not self.subscriptions:
            for topic in self.activity:
                probe = self.node.create_subscription(
                    JointState, topic, partial(self.observe, topic), qos_profile_sensor_data)
                self.subscriptions.append(probe)
        elif not active and self.subscriptions:
            for probe in self.subscriptions:
                self.node.destroy_subscription(probe)
            self.subscriptions.clear()

    def observe(self, topic, msg):
        """Measure incoming rates independently of final recorded message counts."""
        with self.lock:
            self.activity[topic].append(time.monotonic())
            self.names[topic] = tuple(msg.name)

    def inventory(self, cmd_vel):
        """Snapshot publisher types and QoS, only using known compatible vendor types."""
        topics = dict(BASE_TOPICS)
        graph = dict(self.node.get_topic_names_and_types())
        if cmd_vel:
            topics["/cmd_vel"] = "geometry_msgs/msg/Twist"
        if not self.node.count_publishers(BATTERY):
            topics.update({f"/battery_controller/battery{i}": BATTERY_TYPE for i in (1, 2)})
        for name in (*self.references, "/d1_max_slam/ground_truth", "/kiss_slam/odometry", "/fast_lio/odometry"):
            types = graph.get(name, [])
            if len(types) == 1 and self.node.count_publishers(name):
                topics.setdefault(name, types[0])
            elif name in self.references:
                topics.setdefault(name, None)
        inventory = {}
        for name, expected in topics.items():
            endpoints = self.node.get_publishers_info_by_topic(name)
            publishers = [{"node": i.node_namespace.rstrip("/") + "/" + i.node_name,
                           "type": i.topic_type, "reliability": i.qos_profile.reliability.name,
                           "durability": i.qos_profile.durability.name, "depth": i.qos_profile.depth}
                          for i in endpoints]
            usable = bool(expected) and all(i.topic_type == expected for i in endpoints)
            if name in (SENSOR, MC_STATE) and name not in self.definitions:
                usable = False
            inventory[name] = {"expected_type": expected, "publishers": publishers, "selected": usable}
        return inventory

    def start(self, form, mapping=None):
        """Start one raw recorder, noting the dashboard map active at trial start."""
        details = conditions(form)
        with self.lock:
            if self.phase in ("starting", "recording", "checking"):
                raise ValueError("Capture is busy.")
            free = shutil.disk_usage(self.root).free
            if free <= RESERVE:
                raise ValueError("Less than 4 GiB free. Free up space before recording.")
            inventory = self.inventory(form.get("cmd_vel") is True)
            for topic, times in self.activity.items():
                inventory[topic]["recent_samples"] = sum(time.monotonic() - t < 1 for t in times)
            selected = [name for name, item in inventory.items() if item["selected"]]
            self.trial = Path(tempfile.mkdtemp(prefix=time.strftime("trial_%Y%m%d_%H%M%S_"), dir=self.root))
            self.notes = {
                "trial_id": self.trial.name, "motor_bag_path": "bag", "recording": "combined",
                "mapping_at_start": mapping,
                "ros_distro": os.environ.get("ROS_DISTRO"), "storage_id": "sqlite3", **details,
                "clock_sync": "unknown", "clock_offset_notes": None,
                "segment_origin_ns": None, "segment_origin_source": "motor_bag_first_record",
                "segments": [], "markers": [], "joint_names": [],
                "echo_semantics": "unknown", "state_effort_source": "unknown",
                "joint_zero_and_direction": "unknown", "requested_topics": list(inventory),
                "preflight": inventory, "free_bytes_at_start": free,
                "echo_stats": None, "state_stats": None, "missing_topics": [],
            }
            write_notes(self.trial, self.notes)
            for name, definition in self.definitions.items():
                filename = BASE_TOPICS[name].split("/")[-1] + ".txt"
                (self.trial / filename).write_text(definition, encoding="utf-8")
            command = ["ros2", "bag", "record", "-o", "bag", "-s", "sqlite3", "-b", str(2**31),
                       "--max-cache-size", str(32 * 1024**2), *selected]
            try:
                with (self.trial / "recorder.log").open("wb") as log:
                    self.proc = subprocess.Popen(command, cwd=self.trial, stdin=subprocess.DEVNULL,
                                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            except OSError:
                self.phase = "error"
                self.result = None
                raise
            self.phase = "starting"
            self.started = time.monotonic()
            self.result = self.reason = None
            self.worker = threading.Thread(target=self.monitor, name="motor-inspection")
            self.worker.start()

    def mark(self, form):
        """Persist an operator-confirmed segment boundary using the recorder system clock."""
        action = form.get("action")
        if action not in ACTIONS:
            raise ValueError("Unknown action label.")
        with self.lock:
            if self.phase != "recording":
                raise ValueError("Wait for the recorder to become ready.")
            self.notes["markers"].append({"action": action, "time_ns": time.time_ns(),
                                          "notes": conditions(form)["quality_notes"]})
            write_notes(self.trial, self.notes)

    def stop(self, reason="operator"):
        """Ask only the owned recorder to flush its bag and finish inspection asynchronously."""
        with self.lock:
            if self.phase not in ("starting", "recording"):
                return
            self.phase = "checking"
            self.reason = reason
            self.notes["stop_reason"] = reason
            if self.proc.poll() is None:
                self.proc.send_signal(signal.SIGINT)

    def monitor(self):
        """Track actual storage activity, reserve disk headroom and preserve partial trials."""
        try:
            while self.proc.poll() is None:
                with self.lock:
                    if self.phase == "starting" and any(p.stat().st_size > 0 for p in self.trial.glob("bag/*.db3")):
                        self.phase = "recording"
                    if self.phase == "starting" and time.monotonic() - self.started > 20:
                        self.stop("startup_timeout")
                if shutil.disk_usage(self.root).free <= RESERVE:
                    self.stop("disk_reserve")
                time.sleep(0.5)
            with self.lock:
                self.phase = "checking"
                self.reason = self.reason or "recorder_exit"
                self.notes["stop_reason"] = self.reason
                self.notes["recorder_exit_code"] = self.proc.returncode
                write_notes(self.trial, self.notes)
            notes = inspect_all(self.trial)
            with self.lock:
                self.result = {key: notes[key] for key in (
                    "quality", "missing_topics", "duration_s", "segments", "mapping_at_start", "topic_counts"
                )}
                for stream in ("echo_stats", "state_stats"):
                    self.result[stream] = {key: notes[stream][key] for key in ("count", "hz", "max_gap_ms")}
                self.phase = "saved"
        except Exception as error:
            self.stop("inspection_failed")
            self.proc.wait()
            with self.lock:
                self.phase = "error"
                with (self.trial / "recorder.log").open("a", encoding="utf-8") as log:
                    print(f"Trial inspection failed: {error}", file=log)

    def status(self):
        """Return live source health separately from verified post-recording statistics."""
        with self.lock:
            now = time.monotonic()
            self.last_view = now
            rates = []
            for events in self.activity.values():
                recent = [t for t in events if now - t < 1]
                span = recent[-1] - recent[0] if recent else 0
                rates.append(round((len(recent) - 1) / span) if span >= 0.4 else 0)
            markers = self.notes.get("markers", [])
            return {"phase": self.phase, "trial": self.trial.name if self.trial else None,
                    "reason": self.reason, "result": self.result, "hz": rates,
                    "axes": len(set(self.names.get(ECHO, ())) & set(self.names.get(STATE, ()))) if all(rates) else 0,
                    "elapsed": int(now - self.started) if self.started else 0,
                    "action": markers[-1]["action"] if markers else None,
                    "free_gib": round(shutil.disk_usage(self.root).free / 1024**3, 1)}
