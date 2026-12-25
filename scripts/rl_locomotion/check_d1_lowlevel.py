"""Verify the D1 Max offline low-level profile without a hardware destination."""

import argparse
from contextlib import closing
import math
from pathlib import Path
import sqlite3
import struct
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep
from types import SimpleNamespace
from unittest import TestCase, defaultTestLoader
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from rl_locomotion.hardware.lowlevel import Ack, Command, Frame, HANDSHAKE, Kind, Reading, State, Target
from rl_locomotion.hardware.lowlevel_mock import MockServer, loopback_socket, serve_once, stationary_state
from rl_locomotion.motor_panel.joint_drive import sensor_status_clear
from rl_locomotion.motor_panel.udp_capture import UdpCapture, review
from rl_locomotion.motor_panel.udp_jog import UdpJog, axis_profiles, hardware_limits, physical_fault
from rl_locomotion.motor_panel.udp_session import UdpSession


def project_names() -> tuple[str, ...]:
    """Read the project vector order independently from the wire codec."""
    path = ROOT / "sim/robots/d1_max/d1_max_actuators.yaml"
    names = tuple(row[1] for row in yaml.safe_load(path.read_text(encoding="utf-8"))["axes"])
    if len(names) != 16 or len(set(names)) != 16:
        raise ValueError("The project must specify 16 distinct hardware names.")
    return names


def project_profiles():
    """Load the calibration fixture for packet checks without importing MuJoCo."""
    path = ROOT / "sim/robots/d1_max/d1_max_actuators.yaml"
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    legs = {mode: {group: base | changes.get(group, {})
                   for group, base in config["leg_gains"].items()}
            for mode, changes in config["motion_overrides"].items()}
    return {axis: axis_profiles(group, legs, config["wheel_modes"])
            for _, axis, group in config["axes"]}


def fixture_limits(names, measured=None):
    """Use centered synthetic coordinates unless a measured range is supplied."""
    axes = [dict(name=n, limits=[-math.pi, math.pi], limit=33 if n.endswith("4_foot") else 150)
            for n in names]
    return hardware_limits(axes, ([1] * len(names), [0] * len(names)), measured)


class Checks(TestCase):
    """Exercise fixed byte vectors, independent timeouts and loopback traffic."""

    def test_wire(self):
        """Compare against explicit offsets, including the two different tail layouts."""
        hello = (bytes.fromhex("4a4b535a 01 78563412 1800 04030201")
                 + b"ZSM-1" + bytes(11) + b"01.00.00")
        self.assertEqual(Frame(Kind.HANDSHAKE, 0x12345678, 0x101020304, HANDSHAKE).pack(), hello)
        self.assertEqual(Frame.unpack(hello).timestamp_ms, 0x01020304)
        names = project_names()
        self.assertEqual(names[7], "fl4_foot")
        # Map each wire slot to a project row without importing the codec's name table.
        indices = (4, 5, 6, 7, 0, 1, 2, 3, 12, 13, 14, 15, 8, 9, 10, 11)
        targets = {name: Target(position=i + 0.5, velocity=-i, effort=2*i, kp=3*i, kd=i/8)
                   for i, name in enumerate(names)}
        command = Command(targets, b"\x12\x34")
        packet = Frame(Kind.COMMAND, 1, 2, command.pack()).pack()
        self.assertEqual(len(packet), 657)
        self.assertEqual(packet[:15], bytes.fromhex("4a4b535a 07 01000000 8202 02000000"))
        self.assertEqual(packet[655:], b"\x12\x34")
        for slot, i in enumerate(indices):
            self.assertEqual(struct.unpack_from("<5d", packet, 15 + 40*slot),
                             (i + 0.5, -i, 2*i, 3*i, i/8))
        self.assertEqual(Command.unpack(packet[15:]), command)

        raw = bytearray(801)
        raw[:15] = bytes.fromhex("4a4b535a 06 09000000 1203 03000000")
        struct.pack_into("<Q10d", raw, 15, 2**48 + 3, *range(10))
        for slot, i in enumerate(indices):
            struct.pack_into("<5dB", raw, 103 + 41*slot, i, -i, i/2, 30+i, 48, i%2)
        raw[759:795] = bytes(range(36))
        raw[795:] = bytes.fromhex("00004841 5678")
        state = State.unpack(Frame.unpack(raw).payload)
        self.assertEqual((state.stamp, state.imu), (2**48 + 3, tuple(range(10))))
        for i, name in enumerate(names):
            self.assertEqual(state.axes[name], Reading(i, -i, i/2, 30+i, 48, i%2))
        self.assertEqual(state.batteries, bytes(range(36)))
        self.assertEqual((state.illuminance, state.lights), (12.5, b"\x56\x78"))
        self.assertEqual(state.pack(), raw[15:])

    def test_invalid(self):
        """Reject broken headers, partial vectors, non-finite entries and bad flags."""
        packet = Frame(Kind.HANDSHAKE, 1, 2, HANDSHAKE).pack()
        for bad in (b"", packet[:14], packet[:-1], packet+b"x", b"!" + packet[1:],
                    packet[:4]+b"\x99"+packet[5:], packet[:9]+b"\x17\x00"+packet[11:-1],
                    bytes.fromhex("4a4b535a 03 01000000 b104 00000000")+bytes(1201)):
            with self.assertRaises(ValueError):
                Frame.unpack(bad)
        for data in (bytes(641), bytes(643), struct.pack("<d", float("nan")) + bytes(634)):
            with self.assertRaises(ValueError):
                Command.unpack(data)
        for data in (bytes(785), bytes(787), bytes(128)+b"\x02"+bytes(657),
                     bytes(780)+struct.pack("<f", float("inf"))+bytes(2)):
            with self.assertRaises(ValueError):
                State.unpack(data)
        axes = dict(Command.unpack(bytes(642)).axes)
        removed = axes.pop("fl4_foot")
        with self.assertRaises(ValueError):
            Command(axes, bytes(2)).pack()
        axes["unknown"] = removed
        with self.assertRaises(ValueError):
            Command(axes, bytes(2)).pack()

    def test_handshake(self):
        """Check every simulated ACK reason, exclusive ownership and revocation."""
        peer = ("127.0.0.1", 10001)
        hello = Frame(Kind.HANDSHAKE, 17, 0, HANDSHAKE)
        for server, payload, result in (
            (MockServer(enabled=False), HANDSHAKE, Ack.NOT_ENABLED),
            (MockServer(), b"?" + HANDSHAKE[1:], Ack.UNKNOWN_DEVICE),
            (MockServer(), HANDSHAKE[:-1]+b"1", Ack.VERSION_MISMATCH),
            (MockServer(grant=False), HANDSHAKE, Ack.GAIN_CONTROL_FAILED),
        ):
            reply = server.receive(hello._replace(payload=payload).pack(), peer, 1)
            self.assertEqual(Frame.unpack(reply), Frame(Kind.ACK, 17, 1, bytes([result])))
            self.assertIsNone(server.peer)
        server = MockServer()
        command = Frame(Kind.COMMAND, 1, 0, bytes(642)).pack()
        server.receive(command, peer, 0)
        self.assertIsNone(server.command)
        self.assertEqual(Frame.unpack(server.receive(hello.pack(), peer, 1)).payload, b"\0")
        server.receive(command, peer, 2)
        self.assertIsNotNone(server.command)
        for other in (peer, ("127.0.0.1", 10002)):
            reply = server.receive(hello.pack(), other, 3)
            self.assertEqual(Frame.unpack(reply).payload, bytes([Ack.ALREADY_CONNECTED]))
        self.assertEqual(server.peer, peer)
        self.assertEqual(Frame.unpack(server.revoke(4)).kind, Kind.CONTROL_LOST)
        self.assertIsNone(server.peer)
        self.assertIsNone(server.command)

    def test_timers(self):
        """Check independent command age, session age and state publication."""
        server, peer = MockServer(), ("127.0.0.1", 10001)
        server.receive(Frame(Kind.HANDSHAKE, 19, 0, HANDSHAKE).pack(), peer, 0)
        server.receive(Frame(Kind.COMMAND, 1, 0, bytes(642)).pack(), peer, 0)
        self.assertAlmostEqual(server.wait_seconds(1_750_000), 0.00025)
        self.assertIsNone(server.poll(1))
        self.assertEqual(Frame.unpack(server.poll(2)).kind, Kind.STATE)
        self.assertEqual(server.wait_seconds(5_000_000), 0)
        self.assertIsNone(server.poll(3))
        for seq in range(2, 7):
            server.receive(Frame(Kind.HEARTBEAT, seq, 0).pack(), peer, (seq-1)*100)
        self.assertIsNotNone(server.command)
        server.expire(501)
        self.assertIsNone(server.command)
        self.assertEqual(server.peer, peer)
        self.assertIsNotNone(server.poll(800))
        self.assertIsNone(server.poll(801))
        self.assertIsNone(server.peer)

    def test_sequence(self):
        """Reject foreign, duplicate, stale and malformed traffic across uint32 wrap."""
        server, peer = MockServer(), ("127.0.0.1", 10001)
        hello = Frame(Kind.HANDSHAKE, 90, 0, HANDSHAKE).pack()
        server.receive(hello, peer, 0)
        for now, seq in enumerate((0x7FFFFFFF, 0xFFFFFFFE, 0xFFFFFFFF), 1):
            server.receive(Frame(Kind.HEARTBEAT, seq, 0).pack(), peer, now*100)
        server.receive(Frame(Kind.COMMAND, 0, 0, bytes(642)).pack(), peer, 400)
        self.assertIsNotNone(server.command)
        server.receive(Frame(Kind.HEARTBEAT, 1, 0).pack(), peer, 500)
        for seq in (0, 1, 0x80000001, 0xFFFFFFFF):
            server.receive(Frame(Kind.DISCONNECT, seq, 0).pack(), peer, 600)
        server.receive(Frame(Kind.DISCONNECT, 2, 0).pack(), ("127.0.0.1", 10002), 650)
        server.receive(Frame(Kind.HEARTBEAT, 2, 0, b"x").pack(), peer, 700)
        bad = bytes(632) + struct.pack("<d", float("nan")) + bytes(2)
        server.receive(Frame(Kind.COMMAND, 2, 0, bad).pack(), peer, 750)
        server.expire(800)
        self.assertEqual(server.peer, peer)
        server.expire(801)
        self.assertIsNone(server.peer)
        self.assertIsNone(server.command)
        server.receive(hello, peer, 802)
        self.assertIsNone(server.command)
        server.receive(Frame(Kind.DISCONNECT, 1, 0).pack(), peer, 803)
        self.assertIsNone(server.peer)

    def test_sensor(self):
        """Only enabled, fault-free rows with complete empty diagnostics may pass."""
        sample = SimpleNamespace(error=[1]*16, error_msg=[""]*16)
        self.assertTrue(sensor_status_clear(sample))
        for code in (0, 2, 3, 255):
            sample.error[7] = code
            self.assertFalse(sensor_status_clear(sample))
        sample.error[7] = 1
        sample.error_msg[1] = "fault"
        self.assertFalse(sensor_status_clear(sample))
        sample.error_msg = [""]*15
        self.assertFalse(sensor_status_clear(sample))
        self.assertFalse(sensor_status_clear(None))

    def test_udp(self):
        """Exercise the actual loopback transport without model dependencies."""
        self.loopback(0.25)

    def test_panel_session(self):
        """Check the panel's real socket against a loopback peer, including failures."""
        for outcome in ("manual", "denied", "lost", "state_timeout", "telemetry"):
            with self.subTest(outcome=outcome), loopback_socket() as sock:
                feedback = dict(stale=False, enabled=True, hw=False, sw=None, owner="robot_remote",
                                ownerStamp=1, age=0, quiet=True, motion=4)
                bridge = SimpleNamespace(allow_control=False, topics=None, state=feedback.copy)
                session = UdpSession(bridge, sock.getsockname(), project_names())
                sock.settimeout(1)
                try:
                    ticket = session.snapshot(feedback)["ticket"]
                    body = dict(ticket=ticket, confirm=True)
                    with self.assertRaises(ValueError):
                        session.start(dict(body, confirm=False))
                    feedback["hw"] = True
                    with self.assertRaises(ValueError):
                        session.start(body)
                    feedback.update(hw=False, quiet=False)
                    result = session.start(body)
                    with self.assertRaises(ValueError):
                        session.start(body)
                    with self.assertRaises(ValueError):
                        session.renew({"lease": "foreign"})
                    session.renew({"lease": result["lease"]})
                    packet, peer = sock.recvfrom(2048)
                    hello = Frame.unpack(packet)
                    self.assertEqual((hello.kind, hello.payload), (Kind.HANDSHAKE, HANDSHAKE))
                    ack = Ack.ALREADY_CONNECTED if outcome == "denied" else Ack.OK
                    sock.sendto(Frame(Kind.ACK, hello.seq + 1, 0, bytes([ack])).pack(), peer)
                    sock.sendto(Frame(Kind.ACK, hello.seq, 0, bytes([ack])).pack(), peer)
                    if outcome != "denied":
                        self.assertEqual(Frame.unpack(sock.recv(2048)).kind, Kind.HEARTBEAT)
                        feedback.update(owner="robot_lowlevel_server", ownerStamp=2)
                        if outcome == "lost":
                            sock.sendto(Frame(Kind.CONTROL_LOST, 1, 0).pack(), peer)
                        elif outcome == "telemetry":
                            feedback["stale"] = True
                        elif outcome == "manual":
                            state = stationary_state(1)
                            state.axes["fl4_foot"] = Reading(3, -1, 0, 27, 48, 1)
                            sock.sendto(Frame(Kind.STATE, 1, 0, state.pack()).pack(), peer)
                            deadline = monotonic() + 1
                            while not session.snapshot(feedback)["states"] and monotonic() < deadline:
                                sleep(0.005)
                            self.assertEqual(session.snapshot(feedback)["rows"][7].position, 3)
                            session.stop({"attempt": result["attempt"]})
                    session.thread.join(timeout=1)
                    info = session.snapshot(feedback)
                    self.assertEqual(info["phase"], outcome)
                    self.assertFalse(info["active"] or info["observed"])
                    self.assertEqual(info["rejected"], 1)
                    if outcome not in ("denied", "lost"):
                        frame = Frame.unpack(sock.recv(2048))
                        while frame.kind == Kind.HEARTBEAT:
                            frame = Frame.unpack(sock.recv(2048))
                        self.assertEqual((frame.kind, frame.payload), (Kind.DISCONNECT, b""))
                    feedback.update(stale=False, owner="robot_remote", ownerStamp=3)
                    self.assertTrue(session.snapshot(feedback)["observed"])
                    with self.assertRaises(ValueError):
                        session.start(body)
                finally:
                    session.close()

    def test_experimental_targets(self):
        """Check every hardware target, raw coordinates, release frames and fault latch."""
        names = project_names()
        rows = [Reading(i/100, 0, 0, 30, 48, 1) for i in range(16)]
        baseline = {n: Target(row.position, 0, 0, 0, 0) for n, row in zip(names, rows)}
        profiles = project_profiles()
        for i, name in enumerate(names):
            jog = UdpJog(names, profiles, fixture_limits(names))
            ticket = jog.snapshot(None)["ticket"]
            wheel = name.endswith("4_foot")
            body = dict(name=name, ticket=ticket, delta=-0.1 if wheel else 0.005, duration=0.2,
                        profile="drive" if wheel else "sport")
            for bad in (dict(body, confirm=True), dict(body, kp=20), dict(body, duration=0),
                        dict(body, profile="sport" if wheel else "drive"), dict(body, profile=None),
                        {k: v for k, v in body.items() if k != "profile"},
                        dict(body, delta=math.nan), dict(body, delta=0), dict(body, delta=True),
                        dict(body, duration=-1), dict(body, duration=math.inf), dict(body, name="unknown")):
                with self.assertRaises(ValueError):
                    jog.start(bad, rows, bytes(2), 0)
            jog.start(body, rows, b"\x01\x02", 0)
            for t in (0, 0.03, 0.06, 0.1):
                received = Command.unpack(jog.payload(t))
                jog.sent(t)
            expected = baseline.copy()
            pair = profiles[name][body["profile"]]
            expected[name] = (Target(i/100, -0.1, -0.1 * pair["ff_per_rad_s"], 0, 0.2) if wheel else
                              Target(i/100+0.005, 0, 0, pair["kp"], pair["kd"]))
            self.assertEqual(received, Command(expected, b"\x01\x02"))
            if wheel:
                jog.stop(ticket)
            else:
                shifted = list(rows)
                shifted[(i+1)%16] = Reading(0.2, 0.5, 0, 30, 48, 0)
                jog.observe(shifted)
                jog.observe(rows)
            for t in (0.11, 0.13, 0.15):
                self.assertEqual(Command.unpack(jog.payload(t)).axes, baseline)
                jog.sent(t)
            self.assertEqual(jog.status["phase"], "stopped" if wheel else "interrupted")
            self.assertEqual(jog.status["peakTarget"], expected[name]._asdict())
            self.assertIsNone(jog.payload(1))
            with self.assertRaises(ValueError):
                jog.start(body, rows, bytes(2), 2)
            fresh = dict(body, ticket=jog.snapshot(None)["ticket"])
            jog.start(fresh, rows, bytes(2), 2)
            jog.stop(fresh["ticket"])
            self.assertIsNone(jog.payload(2.001))
            self.assertFalse(jog.active)
            self.assertEqual(jog.status["count"], 0)

    def test_calibrated_profiles(self):
        """Check the full signed waveform for both wheel and all leg gain sets."""
        names, profiles = project_names(), project_profiles()
        rows = [Reading(0.1, 0, 0, 30, 48, 1)] * 16
        for name, profile, kp, kd, ff in (
            ("fl4_foot", "drive", 0, 0.2, 1/45), ("fr4_foot", "hold", 0, 0.5, 1/18),
            ("br1_hip_roll", "sport", 90, 0.884, 0), ("bl1_hip_roll", "crawl", 60, 0.884, 0),
            ("fr2_hip_pitch", "crawl", 120, 0.927, 0),
            ("fl3_knee_pitch", "knee_same", 120, 0.829, 0),
        ):
            jog = UdpJog(names, profiles, fixture_limits(names))
            jog.start(dict(name=name, profile=profile, delta=-0.01, duration=0.2,
                           ticket=jog.snapshot(None)["ticket"]), rows, bytes(2), 0)
            for step in range(10):
                t = step / 50
                row = Command.unpack(jog.payload(t)).axes[name]
                jog.sent(t)
                offset = -0.01 * math.sin(math.pi * t / 0.2)**2
                self.assertEqual((row.kp, row.kd), (kp, kd))
                self.assertAlmostEqual(row.position, 0.1 if ff else 0.1 + offset)
                self.assertAlmostEqual(row.velocity, offset if ff else 0.0)
                self.assertAlmostEqual(row.effort, ff * offset)

    def test_udp_requested_range(self):
        """Accept peaks beyond the old presets while detecting unexpected travel."""
        names = project_names()
        for name, peak in (("fl4_foot", 1.2), ("bl3_knee_pitch", -0.12)):
            i = names.index(name)
            rows = [Reading(0, 0, 0, 30, 48, 1)] * 16
            rows[i] = rows[i]._replace(position=3 if name.endswith("4_foot") else 0)
            jog = UdpJog(names, project_profiles(), fixture_limits(names))
            body = dict(name=name, ticket=jog.snapshot(None)["ticket"], delta=peak,
                        profile="drive" if name.endswith("4_foot") else "sport",
                        duration=1)
            jog.start(body, rows, bytes(2), 0)
            for step in range(53):
                t = step / 50
                target = Command.unpack(jog.payload(t)).axes[name]
                jog.sent(t)
                if step == 25:
                    self.assertAlmostEqual(target.velocity if jog.wheel else target.position, peak)
                if jog.wheel:
                    displacement = peak * (min(t, 1) - math.sin(math.tau*min(t, 1))/math.tau) / 2
                    q = math.remainder(3 + displacement, math.tau)
                    speed = target.velocity
                else:
                    q = target.position
                    speed = math.pi * peak * math.sin(math.tau*min(t, 1))
                rows[i] = rows[i]._replace(position=q, velocity=speed)
                jog.observe(rows)
            self.assertEqual(jog.status["phase"], "finished")
            self.assertAlmostEqual(jog.status["peakTravel"], abs(peak) / (2 if jog.wheel else 1))
            short = dict(body, ticket=jog.snapshot(None)["ticket"], duration=0.05)
            jog.start(short, rows, bytes(2), 2)
            jog.payload(2)
            jog.sent(2)
            rows[i] = rows[i]._replace(position=rows[i].position - math.copysign(0.2, peak))
            jog.observe(rows)
            self.assertIsNone(jog.reason)
            rows[i] = rows[i]._replace(velocity=130)
            jog.observe(rows)
            self.assertEqual(jog.reason, "limit")
            self.assertEqual(jog.status["detail"]["field"], "speed")

    def test_knee_with_passive_motion(self):
        """Finish a five-second knee pulse despite passive travel above both old cutoffs."""
        names = project_names()
        limits = fixture_limits(names)
        knee, other = "fl3_knee_pitch", "fl4_foot"
        i, j = names.index(knee), names.index(other)
        rows = [Reading(0, 0, 0, 30, 48, 1)] * 16
        rows[i] = rows[i]._replace(position=1.825)
        jog = UdpJog(names, project_profiles(), limits)
        body = dict(ticket=jog.snapshot(None)["ticket"], name=knee, profile="sport",
                    delta=-0.2, duration=5)
        self.assertIsNone(jog.start(body, rows, bytes(2), 0))
        for step in range(253):
            now = step / 50
            target = Command.unpack(jog.payload(now))
            jog.sent(now)
            self.assertEqual(target.axes[other], Target(0, 0, 0, 0, 0))
            rows[i] = rows[i]._replace(position=target.axes[knee].position)
            rows[j] = rows[j]._replace(position=now * 0.2, velocity=0.2)
            jog.observe(rows)
        self.assertEqual(jog.status["phase"], "finished")
        self.assertAlmostEqual(jog.status["peakTravel"], 0.2)
        self.assertEqual(jog.status["passivePeak"]["axis"], other)
        self.assertGreater(jog.status["passivePeak"]["travel"], 0.9)
        self.assertTrue(jog.snapshot(None)["ticket"])

    def test_measured_udp_limits(self):
        """Verify raw feedback precision without rounding or widening jog targets."""
        names = project_names()
        path = ROOT / "sim/robots/d1_max/d1_max_actuators.yaml"
        measured = yaml.safe_load(path.read_text(encoding="utf-8"))["udp_position_limits_rad"]
        limits = fixture_limits(names, measured)
        fallback = fixture_limits(names)
        for name, limit in limits.items():
            if name not in measured:
                self.assertEqual(limit, fallback[name])
                continue
            self.assertEqual(limit["position"], measured[name])
            for edge, sign in zip(measured[name], (-1, 1), strict=True):
                self.assertIsNone(physical_fault(name, limit, edge, 0, 0, requested=True))
                q = edge + sign * 0.00001
                self.assertIsNone(physical_fault(name, limit, q, 0, 0))
                fault = physical_fault(name, limit, q, 0, 0, requested=True)
                self.assertEqual(fault["field"], "target_position")
                self.assertEqual(physical_fault(name, limit, edge + sign * 0.0001, 0, 0)["field"],
                                 "position")
        roll, knee = "fl1_hip_roll", "fl3_knee_pitch"
        self.assertIsNone(physical_fault(roll, limits[roll], 0.00095367431640625, 0, 0))
        self.assertIsNone(physical_fault(knee, limits[knee], 0.00438690185546875, 0, 0))
        for bad in ({roll: [1, 0]}, {roll: [0, math.nan]}, {"fl4_foot": [-1, 1]}):
            with self.assertRaises(ValueError):
                fixture_limits(names, bad)

    def test_physical_boundaries(self):
        """Reject invalid targets before emission and report per-axis faults in flight."""
        names, profiles = project_names(), project_profiles()
        limits = fixture_limits(names)
        knee, wheel = "fl3_knee_pitch", "fl4_foot"
        rows = [Reading(0, 0, 0, 30, 48, 1)] * 16
        jog = UdpJog(names, profiles, limits)
        for name, delta, duration, field in ((knee, 5, 5, "target_position"),
                                             (knee, 0.2, 0.001, "target_speed"),
                                             (wheel, 126, 2, "target_speed")):
            body = dict(ticket=jog.snapshot(None)["ticket"], name=name, delta=delta,
                        profile="drive" if name == wheel else "sport", duration=duration)
            detail = jog.start(body, rows, bytes(2), 0)
            self.assertEqual((detail["axis"], detail["field"]), (name, field))
            self.assertIsNone(jog.payload(0))
            self.assertEqual(jog.status["count"], 0)
        for axis, change, field in ((knee, dict(position=3), "position"),
                                    (wheel, dict(velocity=-130), "speed"),
                                    (wheel, dict(effort=34), "effort"),
                                    (wheel, dict(enabled=0), "enabled"),
                                    (knee, dict(position=1.5), "predicted")):
            jog = UdpJog(names, profiles, limits)
            body = dict(ticket=jog.snapshot(None)["ticket"], name=knee, delta=0.2,
                        profile="sport", duration=5)
            jog.start(body, rows, bytes(2), 0)
            jog.payload(0)
            jog.sent(0)
            readings = rows.copy()
            index = names.index(axis)
            readings[index] = rows[index]._replace(**change)
            jog.observe(readings)
            detail = jog.status["detail"]
            self.assertEqual((detail["axis"], detail["field"]), (axis, field))
            self.assertIsNotNone(detail["limit"])
            self.assertTrue(all(t == Target(0, 0, 0, 0, 0)
                                for t in Command.unpack(jog.payload(0.002)).axes.values()))

    def test_jog_interlocks(self):
        """Check control loss, emergency stops, feedback timeouts and hardware flags."""
        names = project_names()
        ros = dict(stale=False, age=200, hw=False, sw=False, motion=2, ownerStamp=1,
                   owner="robot_lowlevel_server", enabled=True, quiet=False, q=[3]*16,
                   sensorComplete=True, sensor=[[30, 48, 1]]*16, sensorMessages=[None]*16)
        bridge = SimpleNamespace(allow_control=False, topics=None, state=ros.copy)
        session = UdpSession(bridge, ("127.0.0.1", 0), names, jog_profiles=project_profiles(),
                             limits=fixture_limits(names))
        session.info.update(phase="streaming", active=True, states=1, ownerSeen=True,
                            rows=[Reading(0, 0.3, 0, 27, 48, 1)]*16)
        session.last_state, session.page_until = 1, 3
        self.assertIsNone(session._jog_block(ros, 1))
        for field in ("hw", "sw", "motion"):
            problem = session._jog_block(dict(ros, **{field: 1 if field == "motion" else True}), 1)
            self.assertEqual(problem["reason"], "estop")
        self.assertEqual(session._jog_block(ros, 1.06)["reason"], "feedback")
        self.assertEqual(session._guard(3.1, 0), "page_timeout")
        flagged = list(ros["sensor"])
        flagged[2] = [30, 48, 7]
        fault = session._jog_block(dict(ros, sensor=flagged), 1)
        self.assertEqual((fault["axis"], fault["value"]), (names[2], 3))
        ros["owner"] = "robot_remote"
        self.assertEqual(session._guard(1.01, 0), "owner_lost")

    def test_policy_encoder_limits(self):
        """Clip only the requested leg angles and keep actual feedback faults latched."""
        names, profiles = project_names(), project_profiles()
        gains = [profiles[n]["drive" if n.endswith("foot") else "sport"] for n in names]
        preview = SimpleNamespace(dt=0.02, sign=[1]*16, offset=[0]*16,
                                  config=dict(motion="sport", wheelMode="drive", legScale=0.5,
                                              wheelScale=6.2, gains=gains))
        br, fl, wheel = map(names.index, ("br1_hip_roll", "fl1_hip_roll", "fl4_foot"))
        preview.offset[br] = math.pi / 6
        preview.sign[fl] = preview.sign[wheel] = -1
        limits = fixture_limits(names, {names[fl]: [-1.2163, 0.001]})
        lower = -math.radians(39.9) - preview.offset[br]
        limits[names[br]]["position"] = [lower, -0.0005987755982987952]
        bridge = SimpleNamespace(preview=preview, allow_control=False, topics=None)
        session = UdpSession(bridge, ("127.0.0.1", 0), names, limits=limits, policy_trial=True)
        rows = [Reading(0, 0, 0, 25, 48, 1)] * 16
        rows[br] = rows[br]._replace(position=-0.829136848449707)
        rows[fl] = rows[fl]._replace(position=-0.01)
        session.info["rows"], session.lights = rows, bytes(2)
        trial = session.trial
        trial.origin = [row.position for row in rows]
        q, goals, actions = trial.origin.copy(), [0.0]*16, [0.0]*16
        q[br], goals[br], actions[br] = -0.7837409973144531, -0.6970000267028809, -0.9974592924118042
        goals[fl], actions[fl] = -0.49, -1.0
        goals[wheel], actions[wheel] = 3.1, 0.5
        ros = dict(q=q, prediction=dict(targets=goals, action=actions))
        for mode, scale in (("getup", 1.0), ("probe", 0.04), ("custom", 1.0)):
            trial.mode, trial.settings = mode, dict(scale=scale, span=0.02)
            command = Command.unpack(trial._build(ros)).axes
            self.assertIsNone(trial.fault)
            self.assertEqual(command[names[fl]].position, 0.001)
            self.assertEqual(command[names[wheel]].velocity, -3.1 * scale)
            if mode == "getup":
                self.assertEqual(command[names[br]].position, lower)
                self.assertEqual(trial.applied, actions)
            else:
                self.assertLessEqual(abs(command[names[br]].position - rows[br].position), 0.02 + 1e-12)
                self.assertAlmostEqual(trial.applied[fl], -0.022)
        trial.started = 1
        rows[br] = rows[br]._replace(position=lower - 0.001)
        trial.observe(rows)
        self.assertEqual((trial.fault["axis"], trial.fault["field"]), (names[br], "position"))

    def test_policy_scheduling(self):
        """Tolerate asynchronous feedback and jitter without repeating or bursting commands."""
        names, profiles = project_names(), project_profiles()
        gains = [profiles[n]["drive" if n.endswith("foot") else "sport"] for n in names]
        preview = SimpleNamespace(dt=0.02, sign=[1]*16, offset=[0]*16,
                                  config=dict(motion="sport", wheelMode="drive", legScale=0.5,
                                              wheelScale=6.2, gains=gains))
        prediction = dict(status="ok", action=[0]*16, targets=[0.06]*16)
        ros = dict(q=[0.06]*16, stamp="1000000000", stale=False, age=0, prediction=prediction,
                   enabled=True, hw=False, sw=None, motion=4, ownerStamp=1, owner="robot_remote",
                   sensorComplete=True, sensor=[[25, 48, 1]]*16)
        capture = SimpleNamespace(name="test", active=True, ready=True, event=Mock())
        bridge = SimpleNamespace(allow_control=False, topics=None, state=ros.copy, preview=preview,
                                 capture=capture, trial_history=Mock(), mark_sent=Mock())
        session = UdpSession(bridge, ("127.0.0.1", 0), names, limits=fixture_limits(names), policy_trial=True)
        trial = session.trial
        trial.bind(ros)
        ros["owner"] = "robot_lowlevel_server"
        session.info.update(phase="streaming", active=True, stamp="1100", rows=[Reading(0, 0, 0, 25, 48, 1)]*16)
        session.last_state, session.page_until, session.lease, session.lights = 1, 3, "page", bytes(2)
        with patch("rl_locomotion.motor_panel.policy_trial.monotonic", return_value=1) as clock:
            ticket = trial.snapshot(ros, 1)["ticket"]
            trial.request(dict(lease="page", mode="getup", record="test", ticket=ticket), True)
            trial.request(dict(lease="page", mode="getup"), False)
            for ms, decision, send in [(1, 1, True), (21, 2, True), (53, 3, True),
                                       (62, 4, False), (74, 4, True), (95, 5, False),
                                       (115, 7, True), (137, 7, False)]:
                now = clock.return_value = session.last_state = 1 + ms / 1000
                ros.update(decision=decision, stamp=str(1_000_000_000 + decision * 20_000_000),
                           prediction=dict(status="skew") if decision == 5 else prediction)
                reason, payload = trial.tick(now)
                self.assertIsNone(reason)
                self.assertEqual(bool(payload), send)
                if payload:
                    bridge.mark_sent.return_value = decision
                    trial.sent(decision)
            self.assertEqual(trial.count, 5)
            self.assertGreater(trial.peak_difference, 0.05)
            self.assertGreater(trial.peak_skew_ms, 50)
            ros["hw"] = True
            self.assertEqual(trial.tick(1.137), ("estop", None))
            ros["hw"] = False
            trial.fault = None
            trial.hold_until = 1.4
            self.assertEqual(trial.tick(1.216), ("decision_timeout", None))

    def test_udp_output_gate(self):
        """Exercise the motion session on loopback with both motion opt-in settings."""
        names = project_names()
        for allowed in (False, True):
            with self.subTest(allowed=allowed), loopback_socket() as sock, TemporaryDirectory() as tmp:
                ros = dict(stale=False, age=0, enabled=True, owner="robot_remote", ownerStamp=1,
                           motion=2, quiet=True, hw=False, sw=None, q=[0]*16, sensorComplete=True,
                           sensor=[[25, 48, 1]]*16, sensorMessages=[None]*16)
                bridge = SimpleNamespace(allow_control=False, topics=None, state=ros.copy)
                client = UdpSession(bridge, sock.getsockname(), names,
                                    jog_profiles=project_profiles() if allowed else None,
                                    limits=fixture_limits(names),
                                    capture_root=Path(tmp))
                server = MockServer()
                state = stationary_state(1)._replace(
                    axes={n: Reading(0, 0, 0, 25, 48, 1) for n in names})
                try:
                    self.assertIsNone(client.snapshot(dict(ros, motion=1))["ticket"])
                    hello = client.snapshot(ros)["ticket"]
                    self.assertTrue(hello)
                    result = client.start(dict(ticket=hello, confirm=True))
                    if allowed:
                        self.assertFalse(client.pulse(dict(lease=result["lease"]))["queued"])
                    else:
                        with self.assertRaises(ValueError):
                            client.pulse(dict(lease=result["lease"]))
                    serve_once(sock, server)
                    ros.update(owner="robot_lowlevel_server", ownerStamp=2)
                    deadline = monotonic() + 1
                    while monotonic() < deadline:
                        serve_once(sock, server, state=state)
                        info = client.snapshot(ros)
                        if info["states"] >= 10 and info["ownerSeen"]:
                            break
                    self.assertGreaterEqual(info["states"], 10)
                    self.assertIsNone(server.command)
                    capture = dict(lease=result["lease"], note="Loopback")
                    with self.assertRaises(ValueError):
                        client.start_capture(dict(capture, lease="foreign"))
                    trial = client.start_capture(capture)
                    with self.assertRaises(ValueError):
                        client.start_capture(capture)
                    with self.assertRaises(ValueError):
                        client.stop_capture(dict(trial, lease="foreign"))
                    self.assertFalse(client.review_capture({})["names"])
                    if not allowed:
                        self.assertNotIn("jog", info)
                        with self.assertRaises(ValueError):
                            client.pulse(dict(lease=result["lease"]))
                        client.close()
                        saved = client.review_capture(trial)
                        self.assertEqual(saved["trial"]["outcome"], "shutdown")
                        self.assertFalse(saved["jogs"])
                        continue
                    self.assertIsNone(client.snapshot(dict(ros, q=[1]*16, quiet=False))["jog"]["reason"])
                    ticket = client.snapshot(ros)["jog"]["ticket"]
                    body = dict(name="fl4_foot", profile="drive", delta=0.8, duration=0.6, lease=result["lease"],
                                ticket=ticket)
                    with self.assertRaises(ValueError):
                        client.pulse(dict(body, lease="another page"))
                    client.pulse(body)
                    with self.assertRaises(ValueError):
                        client.pulse(body)
                    peak = 0
                    deadline = monotonic() + 1.5
                    while monotonic() < deadline:
                        serve_once(sock, server, state=state)
                        if server.command:
                            peak = max(peak, server.command.axes["fl4_foot"].velocity)
                        status = client.snapshot(ros)["jog"]
                        if not status["active"]:
                            break
                    self.assertEqual(status["phase"], "finished")
                    self.assertGreater(peak, 0.75)
                    self.assertEqual(status["releases"], 3)
                    self.assertTrue(all(t == Target(0, 0, 0, 0, 0) for t in server.command.axes.values()))
                    client.stop_capture(dict(trial, lease=result["lease"]))
                    client.capture.worker.join(timeout=1)
                    self.assertTrue(client.snapshot(ros)["active"])
                    self.assertEqual(client.snapshot(ros)["capture"]["phase"], "saved")
                    saved = client.review_capture(trial)
                    self.assertEqual(saved["trial"]["commands"], status["count"])
                    self.assertEqual(saved["trial"]["note"], capture["note"])
                    jog, = saved["jogs"]
                    self.assertEqual((jog["axis"], jog["delta"], jog["duration_s"], jog["phase"]),
                                     ("fl4_foot", 0.8, 0.6, "finished"))
                    plot = client.review_capture(dict(trial, jog=1))
                    self.assertEqual(jog["profile"], "drive")
                    self.assertAlmostEqual(jog["ff_per_rad_s"], 1/45)
                    self.assertEqual({k: plot["peakTarget"][k] for k in Target._fields},
                                     status["peakTarget"])
                    self.assertAlmostEqual(status["peakTarget"]["effort"], peak/45)
                    self.assertAlmostEqual(max(v for t, v in plot["commands"]), peak)
                    self.assertEqual({v for t, v in plot["states"]}, {0})
                    with closing(sqlite3.connect(client.capture.path)) as db:
                        self.assertEqual(db.execute("SELECT COUNT(*) FROM commands").fetchone()[0],
                                         16 * status["count"])
                        self.assertEqual(db.execute("SELECT SUM(release) FROM frames").fetchone()[0], 3)
                finally:
                    client.close()

    def test_capture_data(self):
        """Keep clocks, rejected datagrams and hardware names through a partial trial."""
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            sample = stationary_state(2**64 - 1)
            sample.axes["bl3_knee_pitch"] = Reading(-0.1, 0.2, -0.3, 27, 48, 1)
            packet = Frame(Kind.STATE, 42, 123, sample.pack()).pack()
            jog = UdpJog(project_names(), project_profiles(), fixture_limits(project_names()))
            rows = [sample.axes[n] for n in jog.names]
            jog.start(dict(name="bl3_knee_pitch", profile="crawl", delta=-0.04, duration=1,
                           ticket=jog.snapshot(None)["ticket"]), rows, bytes(2), 0)
            recording = UdpCapture(root, "Partial")
            try:
                recording.packet(b"bad", accepted=False)
                recording.packet(packet)
                recording.begin_jog(jog)
                recording.packet(Frame(Kind.COMMAND, 11, 88, jog.payload(0)).pack(), tx=True)
            finally:
                recording.stop("manual_stop")
                recording.worker.join(timeout=2)
            self.assertEqual(recording.snapshot()["phase"], "saved")
            trial = dict(name=recording.name)
            self.assertEqual(review(root, {})["names"], [recording.name])
            self.assertEqual(review(root, trial)["jogs"][0]["phase"], "partial")
            self.assertEqual(review(root, dict(trial, jog=1))["states"][0][1], -0.1)
            with closing(sqlite3.connect(recording.path)) as db:
                self.assertEqual(db.execute("SELECT seq,timestamp_ms,device_stamp,packet "
                                            "FROM frames WHERE kind=6").fetchone(),
                                 (42, 123, str(2**64 - 1), packet))
                self.assertEqual(db.execute("SELECT packet FROM frames WHERE accepted=0").fetchone(),
                                 (b"bad",))
                self.assertEqual(db.execute("SELECT COUNT(*) FROM states").fetchone(), (16,))
            for bad in (dict(name="../" + recording.name), dict(trial, jog=0), dict(trial, jog=True),
                        dict(trial, path=tmp), dict(trial, jog=2)):
                with self.assertRaises(ValueError):
                    review(root, bad)

    def test_capture_failure(self):
        """Report a non-writable destination without interrupting the caller."""
        with TemporaryDirectory() as tmp:
            root = Path(tmp) / "file"
            root.touch()
            recording = UdpCapture(root, "")
            recording.worker.join(timeout=2)
            self.assertEqual(recording.snapshot()["phase"], "error")
            self.assertEqual(recording.error, "storage")
            self.assertFalse(recording.active)

    def check_bench_link(self, direct, linked):
        """Compare both panel paths at four times for both directions on every axis."""
        self.assertEqual({a["name"]: a["profiles"] for a in direct.scene.axes}, project_profiles())
        direct.reset()
        direct.acquire()
        linked.acquire(loopback=True)
        try:
            for name in project_names():
                for sign in (1, -1):
                    delta = sign * (0.25 if name.endswith("4_foot") else 0.01)
                    body = dict(name=name, delta=delta, duration=0.3)
                    direct.jog(body)
                    linked.jog(body)
                    for steps in (40, 35, 10, 65):
                        direct.advance(steps)
                        linked.advance(steps)
                        if steps == 35:
                            target = linked.link.server.command.axes[name]
                            if name.endswith("4_foot"):
                                self.assertAlmostEqual(target.effort, target.velocity / 45)
                                self.assertGreater(abs(target.effort), 0)
                        expected, received = direct.state(), linked.state()
                        for field in ("q", "v", "effort"):
                            self.assertEqual(expected[field], received[field])
                    result = received["loopback"]
                    self.assertEqual((result["frames"], result["states"]), (151, 150))
                    self.assertTrue(result["restored"])
                    self.assertGreater(result["peakSpeed"], 0)
                    self.assertEqual(linked.link.server.command.axes, linked.link.reference)
            linked.jog(dict(name="fl4_foot", delta=-0.25, duration=0.5))
            linked.advance(25)
            linked.stop_jog()
            self.assertEqual(linked.state()["loopback"]["phase"], "stopped")
            self.assertEqual(linked.link.server.command.axes, linked.link.reference)
        finally:
            linked.release()
        self.assertIsNone(linked.link)
        print("PASS panel UDP loopback vs direct MuJoCo for 32 pulses, stop and release")

    def loopback(self, speed, bench=None):
        """Drive a named mock target and return independent feedback via UDP."""
        server = MockServer()
        names = project_names()
        name = "fl4_foot"
        targets = {n: Target(0, speed if n == name else 0, 0, 0, 0.2) for n in names}
        with loopback_socket() as sock, loopback_socket() as client:
            client.settimeout(1)
            client.connect(sock.getsockname())
            client.send(Frame(Kind.HANDSHAKE, 95, 0, HANDSHAKE).pack())
            serve_once(sock, server, now_ms=0)
            self.assertEqual(Frame.unpack(client.recv(2048)), Frame(Kind.ACK, 95, 0, b"\0"))
            client.send(Frame(Kind.HEARTBEAT, 1, 1).pack())
            serve_once(sock, server, now_ms=1)
            client.send(Frame(Kind.COMMAND, 2, 1, Command(targets, bytes(2)).pack()).pack())
            serve_once(sock, server, now_ms=1)
            self.assertEqual(server.command.axes, targets)
            state = stationary_state(151)
            if bench is not None:
                self.assertEqual(tuple(bench.scene.names), names)
                bench.reset()
                bench.acquire()
                before = bench.q.copy()
                bench.start(dict(name=name, duration=0.3, **server.command.axes[name]._asdict()))
                bench.advance(round(0.15 / bench.model.opt.timestep))
                state = state._replace(axes={
                    n: Reading(bench.q[i], bench.v[i], bench.effort[i], 0, 0, 1)
                    for i, n in enumerate(names)
                })
            serve_once(sock, server, now_ms=151, state=state)
            feedback = State.unpack(Frame.unpack(client.recv(2048)).payload)
            self.assertEqual(feedback, state)
            if bench is not None:
                for i, n in enumerate(names):
                    axis = feedback.axes[n]
                    if n == name:
                        self.assertGreater(axis.velocity*speed, 0)
                        self.assertGreater((axis.position-before[i])*speed, 0)
                    else:
                        self.assertEqual((axis.position, axis.velocity, axis.effort), (before[i], 0, 0))
                print(f"PASS {name} target={speed:+.3f} measured={feedback.axes[name].velocity:+.6f}"
                      " rad/s at 150 ms, 15 inactive axes unchanged")
            client.send(Frame(Kind.DISCONNECT, 3, 152).pack())
            serve_once(sock, server, now_ms=152)
            self.assertIsNone(server.peer)
            self.assertIsNone(server.command)


def main():
    """Run repeatable checks or serve synthetic feedback on an ephemeral local port."""
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--mujoco", action="store_true", help="Also run the MuJoCo wheel bench.")
    modes.add_argument("--serve", action="store_true", help="Run the loopback mock until Ctrl+C.")
    args = parser.parse_args()
    if args.serve:
        with loopback_socket() as sock:
            print(f"Offline UDP mock listening on {sock.getsockname()} (static feedback)", flush=True)
            server = MockServer()
            try:
                while True:
                    serve_once(sock, server)
            except KeyboardInterrupt:
                return
    for name in defaultTestLoader.getTestCaseNames(Checks):
        Checks(name).debug()
        print("PASS", name)
    if args.mujoco:
        from rl_locomotion.motor_panel.model import Bench, Model

        checks = Checks()
        bench = Bench(Model())
        for speed in (0.25, -0.25):
            checks.loopback(speed, bench)
        checks.check_bench_link(bench, Bench(bench.scene))


if __name__ == "__main__":
    main()
