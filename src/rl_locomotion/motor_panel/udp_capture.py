"""Asynchronous recording and read-only review of D1 Max UDP experiments."""

import json

from .. import RESULTS
from ..hardware.lowlevel import Command, Frame, Kind, State
from .capture_store import TrialWriter, open_trial, trial_names


CAPTURE_ROOT = RESULTS / "udp_capture"
SCHEMA = """
PRAGMA user_version = 3;
CREATE TABLE trial (
    started_utc TEXT, origin_ns INTEGER, note TEXT, duration_ns INTEGER,
    outcome TEXT, states INTEGER, commands INTEGER, rejected INTEGER, max_state_gap_ns INTEGER
);
CREATE TABLE jogs (
    id INTEGER PRIMARY KEY, start_ns INTEGER, end_ns INTEGER, axis TEXT, field TEXT,
    delta REAL, duration_s REAL, origin_rad REAL, kp REAL, kd REAL,
    phase TEXT, fault TEXT, sent INTEGER, releases INTEGER,
    peak_speed REAL, peak_travel REAL, profile TEXT, ff_per_rad_s REAL, fault_detail TEXT
);
CREATE TABLE frames (
    id INTEGER PRIMARY KEY, t_ns INTEGER, direction TEXT, kind INTEGER, seq INTEGER,
    timestamp_ms INTEGER, device_stamp TEXT, accepted INTEGER, jog_id INTEGER,
    release INTEGER, packet BLOB
);
CREATE INDEX frame_time ON frames(t_ns);
CREATE TABLE states (
    frame_id INTEGER, axis TEXT, position REAL, velocity REAL, effort REAL,
    temperature REAL, voltage REAL, enabled INTEGER, PRIMARY KEY(frame_id, axis)
) WITHOUT ROWID;
CREATE TABLE commands (
    frame_id INTEGER, axis TEXT, position REAL, velocity REAL, effort REAL,
    kp REAL, kd REAL, PRIMARY KEY(frame_id, axis)
) WITHOUT ROWID;
"""


class UdpCapture(TrialWriter):
    """Record UDP packets and the associated motor pulses in one trial."""

    def __init__(self, root, note):
        """Initialize packet counters before starting the background writer."""
        self.states = self.commands = self.rejected = self.jogs = 0
        self.last_state = self.current = None
        super().__init__(root, note)

    def snapshot(self):
        """Include packet and jog counts in the trial status."""
        return dict(super().snapshot(), states=self.states, commands=self.commands,
                    rejected=self.rejected, jogs=self.jogs)

    def packet(self, data, *, tx=False, accepted=True, release=False, stamp=None):
        """Preserve datagrams as observed, including rejected incoming packets."""
        self._put("packet", (data, tx, accepted, release), stamp)

    def begin_jog(self, jog):
        """Copy the accepted pulse parameters without storing credentials or tickets."""
        self._put("begin", (jog.names[jog.index], "velocity" if jog.wheel else "position",
                            jog.delta, jog.duration, jog.origin[jog.index],
                            jog.gains["kp"], jog.gains["kd"], jog.profile,
                            jog.gains["ff_per_rad_s"]))

    def end_jog(self, jog):
        """Record final pulse metrics, including an interrupted or unsent attempt."""
        status = jog.status
        self._put("end", (status["phase"], status["fault"], status["count"],
                          status["releases"], status["peakSpeed"], status["peakTravel"],
                          status["detail"]))

    def _initialize(self, db):
        """Create the existing version 3 schema for UDP packet captures."""
        db.executescript(SCHEMA)
        db.execute("INSERT INTO trial VALUES (?, ?, ?, NULL, 'incomplete', 0, 0, 0, 0)",
                   (self.started.isoformat(), self.origin, self.note))

    def _finalize(self, db, duration):
        """Close any unfinished pulse and persist final packet statistics."""
        if self.current is not None:
            db.execute("UPDATE jogs SET end_ns=?, phase='partial' WHERE id=?",
                       (duration, self.current))
        db.execute("UPDATE trial SET duration_ns=?, outcome=?, states=?, commands=?, "
                   "rejected=?, max_state_gap_ns=?",
                   (duration, self.outcome, self.states, self.commands,
                    self.rejected, self.max_gap))

    def _record(self, db, t, event, data):
        """Associate received and locally sent frames with the active pulse."""
        if event == "begin":
            self.jogs += 1
            self.current = self.jogs
            db.execute("INSERT INTO jogs (id,start_ns,axis,field,delta,duration_s,origin_rad,"
                       "kp,kd,profile,ff_per_rad_s,phase) VALUES (?,?,?,?,?,?,?,?,?,?,?,'running')",
                       (self.current, t, *data))
        elif event == "end":
            detail = json.dumps(data[-1], allow_nan=False) if data[-1] else None
            db.execute("UPDATE jogs SET end_ns=?,phase=?,fault=?,sent=?,releases=?,"
                       "peak_speed=?,peak_travel=?,fault_detail=? WHERE id=?",
                       (t, *data[:-1], detail, self.current))
            self.current = None
        else:
            self._packet(db, t, *data)

    def _packet(self, db, t, data, tx, accepted, release):
        """Keep raw bytes and both unaligned clocks alongside queryable 16-axis samples."""
        try:
            frame = Frame.unpack(data)
        except ValueError:
            frame = None
        state = None
        if not accepted:
            self.rejected += 1
        elif frame and frame.kind == Kind.STATE and not tx:
            state = State.unpack(frame.payload)
        header = (frame.kind, frame.seq, frame.timestamp_ms) if frame else (None, None, None)
        row = db.execute("INSERT INTO frames VALUES (NULL,?,?,?,?,?,?,?,?,?,?)",
                         (t, "tx" if tx else "rx", *header, str(state.stamp) if state else None,
                          accepted, self.current, release, data)).lastrowid
        if state:
            db.executemany("INSERT INTO states VALUES (?,?,?,?,?,?,?,?)",
                           ((row, name, *axis) for name, axis in state.axes.items()))
            if self.last_state is not None:
                self.max_gap = max(self.max_gap, t - self.last_state)
            self.last_state = t
            self.states += 1
        elif tx and frame and frame.kind == Kind.COMMAND:
            targets = Command.unpack(frame.payload)
            db.executemany("INSERT INTO commands VALUES (?,?,?,?,?,?,?)",
                           ((row, name, *axis) for name, axis in targets.axes.items()))
            self.commands += 1


def review(root, body, writing=None):
    """List local trial IDs or read one saved trial and a bounded plot preview."""
    if not body:
        return trial_names(root, writing)
    number = body.get("jog")
    if (set(body) not in ({"name"}, {"name", "jog"})
            or ("jog" in body and (type(number) is not int or not 0 < number < 2**63))):
        raise ValueError("Invalid trial selection.")
    with open_trial(root, body["name"], writing) as db:
        trial = db.execute("SELECT * FROM trial").fetchone()
        if trial is None:
            raise ValueError("Missing trial metadata.")
        if number is None:
            return dict(trial=dict(trial), jogs=[dict(r) for r in db.execute(
                "SELECT * FROM jogs ORDER BY id")])
        jog = db.execute("SELECT * FROM jogs WHERE id=?", (number,)).fetchone()
        if not jog or jog["end_ns"] is None:
            raise ValueError("No completed interval for this pulse.")
        return _curves(db, jog)


def _curves(db, jog):
    """Preview the selected quantity with baseline and passive feedback on either side."""
    start = jog["start_ns"]
    left, right = max(0, start - 500_000_000), jog["end_ns"] + 1_000_000_000
    step = max(1, (right - left) // 1600)
    field = "velocity" if jog["field"] == "velocity" else "position"
    series = {}
    for table in ("commands", "states"):
        # SQLite takes the value from the row with the minimum time in each bin.
        rows = db.execute(
            f"SELECT MIN(f.t_ns), a.{field} FROM frames f JOIN {table} a ON a.frame_id=f.id "
            "WHERE f.t_ns BETWEEN ? AND ? AND a.axis=? AND f.release=0 "
            "AND (f.jog_id=? OR f.jog_id IS NULL) "
            "GROUP BY (f.t_ns-?)/? ORDER BY MIN(f.t_ns)",
            (left, right, jog["axis"], jog["id"], left, step))
        series[table] = [[(t - start) / 1e9, value] for t, value in rows]
    # The exact peak may fall between chart samples. Read it from the stored commands.
    origin = 0.0 if field == "velocity" else jog["origin_rad"]
    peak = db.execute(
        "SELECT f.seq, c.position, c.velocity, c.effort, c.kp, c.kd "
        "FROM frames f JOIN commands c ON c.frame_id=f.id "
        "WHERE f.t_ns BETWEEN ? AND ? AND f.jog_id=? AND f.release=0 AND c.axis=? "
        f"ORDER BY ABS(c.{field}-?) DESC, f.id LIMIT 1",
        (start, jog["end_ns"], jog["id"], jog["axis"], origin)).fetchone()
    series["peakTarget"] = dict(peak) if peak else None
    return series
