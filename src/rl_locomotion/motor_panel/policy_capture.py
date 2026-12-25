"""Record D1 decisions, feedback and optional UDP transfers on a common host clock."""

from hashlib import sha256
import json
from time import monotonic_ns

from .. import RESULTS
from ..hardware.lowlevel import Command, Frame, Kind
from .capture_store import TrialWriter, open_trial, trial_names


CAPTURE_ROOT = RESULTS / "policy_capture"
SCHEMA = """
PRAGMA user_version = 2;
CREATE TABLE trial (
    started_utc TEXT, origin_ns INTEGER, note TEXT, checkpoint TEXT, nominal_hz REAL,
    duration_ns INTEGER, outcome TEXT, frames INTEGER, predictions INTEGER,
    max_gap_ns INTEGER, prediction_hz REAL
);
CREATE TABLE model (
    checkpoint BLOB, sha256 TEXT, metadata TEXT, calibration_yaml TEXT
);
CREATE TABLE frames (
    id INTEGER PRIMARY KEY, t_ns INTEGER, interval_ns INTEGER, joint_stamp_ns INTEGER,
    imu_stamp_ns INTEGER, sensor_stamp_ns INTEGER, imu_frame TEXT,
    quaternion TEXT, gyro TEXT, acceleration TEXT, skew_ms REAL,
    owner TEXT, owner_received_s REAL, motion_stamp TEXT, motion INTEGER, mode INTEGER,
    control INTEGER, motion_mode INTEGER,
    sdk_enabled INTEGER, hw_estop INTEGER, sw_estop INTEGER, sensor_complete INTEGER,
    status TEXT, inference_ms REAL, history_reset INTEGER,
    observation TEXT, raw_action TEXT, action TEXT
);
CREATE TABLE axes (
    frame_id INTEGER, axis TEXT, position REAL, velocity REAL, effort REAL,
    mapped_position REAL, mapped_velocity REAL, mapped_effort REAL,
    echo_position REAL, echo_velocity REAL, temperature REAL, voltage REAL,
    status_word INTEGER, enabled INTEGER, fault INTEGER, message TEXT,
    raw_action REAL, action REAL, target REAL,
    PRIMARY KEY(axis, frame_id)
) WITHOUT ROWID;
CREATE TABLE events (t_ns INTEGER, phase TEXT, mode TEXT, detail TEXT);
CREATE TABLE packets (
    id INTEGER PRIMARY KEY, t_ns INTEGER, direction TEXT, kind INTEGER, seq INTEGER,
    accepted INTEGER, joint_stamp_ns INTEGER, feedback_seq INTEGER, mode TEXT, packet BLOB
);
CREATE TABLE commands (
    packet_id INTEGER, joint_stamp_ns INTEGER, axis TEXT, position REAL, velocity REAL,
    effort REAL, kp REAL, kd REAL, mapped_target REAL,
    PRIMARY KEY(axis, packet_id)
) WITHOUT ROWID;
"""


def _vector(values):
    """Encode a finite vector without rounding or substituting missing data."""
    return None if values is None else json.dumps(values, allow_nan=False, separators=(",", ":"))


class PolicyCapture(TrialWriter):
    """Save complete encoder frames, including those that cannot produce an action."""

    def __init__(self, root, note, preview):
        """Bind the immutable model snapshot and start a new local experiment."""
        self.metadata = preview.metadata
        self.checkpoint = preview.checkpoint
        self.calibration = preview.calibration
        self.frames = self.predictions = 0
        self.commands = 0
        self.last = None
        super().__init__(root, note)

    def sample(self, arrival_ns, frame, trace):
        """Enqueue one new frame and its detached actor trace before browser polling."""
        self._put("sample", (frame, trace), stamp=arrival_ns)

    def event(self, phase, mode, detail=None):
        """Record trial boundaries and interruption reasons without secrets."""
        self._put("event", (phase, mode, detail))

    def packet(self, data, mode, *, tx=False, accepted=True, stamp=None, decision=None, feedback=None):
        """Record wire bytes and link sent commands to both input streams."""
        self._put("packet", (data, mode, tx, accepted, decision, feedback), stamp)

    def snapshot(self):
        """Expose completed rows and valid predictions per elapsed wall second."""
        status = super().snapshot()
        seconds = ((self.end or monotonic_ns()) - self.origin) / 1e9
        return dict(status, note=self.note, frames=self.frames, predictions=self.predictions, sent=self.commands,
                    hz=round(self.predictions / seconds, 1) if seconds else 0)

    def _initialize(self, db):
        """Archive the loaded weights once per trial, separate from review queries."""
        db.executescript(SCHEMA)
        policy = self.metadata["policy"]
        db.execute("INSERT INTO trial VALUES (?,?,?,?,?,NULL,'incomplete',0,0,0,NULL)",
                   (self.started.isoformat(), self.origin, self.note, policy["checkpoint"], policy["hz"]))
        db.execute("INSERT INTO model VALUES (?,?,?,?)",
                   (self.checkpoint, sha256(self.checkpoint).hexdigest(),
                    json.dumps(self.metadata, allow_nan=False), self.calibration))

    def _record(self, db, t, event, data):
        """Persist an aligned sample and its named axes in the same transaction."""
        if event == "event":
            phase, mode, detail = data
            db.execute("INSERT INTO events VALUES (?,?,?,?)", (t, phase, mode, _vector(detail)))
            return
        if event == "packet":
            self._packet(db, t, *data)
            return
        frame, trace = data
        imu = frame.get("imu") or {}
        p = frame["prediction"]
        gap = t - self.last if self.last is not None else None
        values = (
            t, gap, frame["stamp"], imu.get("stamp"), frame.get("sensorStamp"), imu.get("frame"),
            _vector(imu.get("quaternion")), _vector(imu.get("gyro")), _vector(imu.get("acceleration")),
            p.get("skewMs"), frame["owner"], frame.get("ownerStamp"), frame.get("motionStamp"),
            frame["motion"], frame["mode"], frame["control"], frame.get("motionMode"),
            frame["enabled"], frame["hw"], frame["sw"], frame.get("sensorComplete"), p["status"],
            p.get("inferenceMs"), trace.get("reset"), _vector(trace.get("observation")),
            _vector(trace.get("raw")), _vector(trace.get("action")),
        )
        placeholders = ",".join("?" for _ in values)
        row = db.execute(f"INSERT INTO frames VALUES (NULL,{placeholders})", values).lastrowid
        db.executemany("INSERT INTO axes VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
                       self._axes(row, frame, trace))
        self.frames += 1
        self.predictions += int(p["status"] == "ok")
        self.max_gap = max(self.max_gap, gap or 0)
        self.last = t

    def _packet(self, db, t, data, mode, tx, accepted, decision, feedback):
        """Decode commands only after the socket accepted the complete datagram."""
        try:
            frame = Frame.unpack(data)
        except ValueError:
            frame = None
        row = db.execute(
            "INSERT INTO packets VALUES (NULL,?,?,?,?,?,?,?,?,?)",
            (t, "tx" if tx else "rx", frame.kind if frame else None, frame.seq if frame else None,
             accepted, decision, feedback, mode, data)).lastrowid
        if tx and frame and frame.kind == Kind.COMMAND:
            targets = Command.unpack(frame.payload).axes
            for axis in self.metadata["axes"]:
                target = targets[axis["name"]]
                mapped = (axis["sign"] * target.velocity if axis["wheel"] else
                          axis["sign"] * target.position + axis["offset_rad"])
                db.execute("INSERT INTO commands VALUES (?,?,?,?,?,?,?,?,?)",
                           (row, decision, axis["name"], *target, mapped))
            self.commands += 1

    def _axes(self, row, frame, trace):
        """Pair hardware-order feedback with the corresponding actor output."""
        for i, axis in enumerate(self.metadata["axes"]):
            q, v, effort = frame["q"][i], frame["v"][i], frame["effort"][i]
            sign = axis["sign"]
            temp, voltage, word = frame["sensor"][i] or (None, None, None)
            raw = trace["raw"][axis["actor_index"]] if "raw" in trace else None
            p = frame["prediction"]
            yield (row, axis["name"], q, v, effort, q * sign + axis["offset_rad"], v * sign,
                   effort * sign, frame["echo"][i], frame["echoVelocity"][i], temp, voltage, word,
                   word & 1 if word is not None else None, word >> 1 if word is not None else None,
                   frame["sensorMessages"][i], raw, p["action"][i] if "action" in p else None,
                   p["targets"][i] if "targets" in p else None)

    def _finalize(self, db, duration):
        """Summarize the time span including any pauses between sensor frames."""
        db.execute("UPDATE trial SET duration_ns=?, outcome=?, frames=?, predictions=?, "
                   "max_gap_ns=?, prediction_hz=?",
                   (duration, self.outcome, self.frames, self.predictions, self.max_gap,
                    self.predictions * 1e9 / duration if duration else 0))


def review(root, body, writing=None):
    """Read one axis in bounded time bins without opening the archived checkpoint."""
    if not body:
        return trial_names(root, writing)
    if set(body) != {"name", "axis"} or not isinstance(body["axis"], str):
        raise ValueError("Expected a trial and axis name.")
    with open_trial(root, body["name"], writing) as db:
        trial = db.execute("SELECT * FROM trial").fetchone()
        if not trial:
            raise ValueError("Missing trial metadata.")
        duration = trial["duration_ns"] or db.execute("SELECT MAX(t_ns) FROM frames").fetchone()[0] or 0
        step = max(1, duration // 1600)
        wheel = body["axis"].endswith("4_foot")
        field = "mapped_velocity" if wheel else "mapped_position"
        rows = db.execute(
            f"SELECT MIN(f.t_ns), a.{field}, a.target FROM frames f JOIN axes a ON a.frame_id=f.id "
            "WHERE a.axis=? GROUP BY f.t_ns / ? ORDER BY MIN(f.t_ns) LIMIT 1601",
            (body["axis"], step))
        states, targets = [], []
        for t, measured, target in rows:
            states.append([t / 1e9, measured])
            targets.append([t / 1e9, target])
        sent, events, total = [], [], 0
        if db.execute("PRAGMA user_version").fetchone()[0] >= 2:
            total = db.execute("SELECT COUNT(*) FROM commands WHERE axis=?", (body["axis"],)).fetchone()[0]
            sent = [[r[0] / 1e9, r[1]] for r in db.execute(
                "SELECT MIN(p.t_ns),c.mapped_target FROM packets p JOIN commands c ON p.id=c.packet_id "
                "WHERE c.axis=? GROUP BY p.t_ns / ? ORDER BY MIN(p.t_ns) LIMIT 2001",
                (body["axis"], max(1, duration // 2000) if total > 2000 else 1))]
            events = [dict(r) for r in db.execute("SELECT * FROM events ORDER BY t_ns DESC LIMIT 100")][::-1]
        return dict(trial=dict(trial), states=states, targets=targets, sent=sent, sentCount=total, events=events)
