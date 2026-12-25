"""Start the D1 Max mirror, getup preview, opt-in hardware trials or MuJoCo bench."""

import argparse
from ipaddress import IPv4Address
import os
from pathlib import Path
import re
import sys
import webbrowser

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from rl_locomotion.motor_panel.model import Model
from rl_locomotion.motor_panel.server import Panel, Server, WEB
from rl_locomotion.motor_panel.telemetry import Telemetry


def display_mapping(override: Path | None) -> Path:
    """Prefer the selected replay, then the local fit, then the bundled display fit."""
    if override is not None:
        return override
    replay = ROOT / "results/rl_locomotion/d1_max_replay/joint_mapping.yaml"
    if replay.is_file():
        return replay
    return ROOT / "sim/robots/d1_max/d1_max_display_mapping.yaml"


def main():
    """Load the simulation, start optional SSH telemetry and open the browser."""
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--robot", help="SSH destination for RK telemetry, e.g. robot@HOST")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--policy", type=Path, metavar="CHECKPOINT",
                       help="Preview a trusted getup checkpoint on read-only joint and IMU feedback")
    modes.add_argument("--policy-trial", type=Path, metavar="CHECKPOINT",
                       help="Enable operator-held 16-axis REAL UDP trials with synchronized recording")
    parser.add_argument("--allow-control-request", action="store_true",
                        help="Allow manual HIGH-priority control requests and low-level SDK changes")
    parser.add_argument("--allow-udp-session", action="store_true",
                        help="Allow a confirmed UDP handshake with the RK IPv4 host. "
                             "This can transfer whole-body control.")
    parser.add_argument("--allow-udp-jog", action="store_true",
                        help="Enable direct real motor pulses after UDP session confirmation. "
                             "All unselected joints receive zero gains. No posture support.")
    parser.add_argument("--joint-reference-topic", metavar="TOPIC",
                        help="Verified source of complete 16-axis ROS JointCommand frames")
    parser.add_argument("--joint-command-topic", metavar="TOPIC",
                        help="Verified JointCommand receiver with an independent command timeout")
    parser.add_argument("--known-hosts", type=Path, help="Use a verified SSH known_hosts file")
    parser.add_argument("--soft-stop-client", type=Path,
                        help="Opt in to the SDK stop helper. Requires a numeric robot IPv4 address.")
    parser.add_argument("--mapping", type=Path,
                        help="Override the live mirror's local replay or bundled display mapping")
    parser.add_argument("--port", type=int, default=8765, help="Loopback HTTP port")
    parser.add_argument("--no-browser", action="store_true", help="Do not open a browser")
    args = parser.parse_args()
    checkpoint = args.policy or args.policy_trial
    if checkpoint:
        if not args.robot or not checkpoint.is_file():
            parser.error("Policy modes require --robot and an existing getup checkpoint.")
        if any((args.allow_control_request, args.allow_udp_session, args.allow_udp_jog,
                args.joint_reference_topic, args.joint_command_topic, args.soft_stop_client)):
            parser.error("Policy modes cannot combine with other controls. --policy is read-only.")
        if args.policy_trial and args.mapping:
            parser.error("A trial cannot use a custom display mapping.")
    if args.allow_control_request and not args.robot:
        parser.error("--allow-control-request requires --robot.")
    udp_endpoint = None
    if args.allow_udp_jog and not args.allow_udp_session:
        parser.error("--allow-udp-jog requires --allow-udp-session.")
    if args.allow_udp_session or args.policy_trial:
        if args.allow_control_request or not args.robot:
            parser.error("--allow-udp-session requires --robot without --allow-control-request.")
        try:
            host = IPv4Address(args.robot.split("@")[-1])
        except ValueError:
            parser.error("Use the numeric RK IPv4 address for UDP status.")
        if host.is_multicast or host.is_unspecified or host.is_reserved:
            parser.error("Expected a unicast RK IPv4 address.")
        udp_endpoint = (str(host), 8083)
    topics = (args.joint_reference_topic, args.joint_command_topic)
    if any(topics) and (not all(topics) or not args.allow_control_request or topics[0] == topics[1]):
        parser.error("Joint output requires --allow-control-request and two distinct verified topics.")
    if args.robot and not re.fullmatch(r"(?:[\w.-]+@)?[\w][\w.-]*", args.robot):
        parser.error("Invalid SSH destination.")
    stop = None
    if args.soft_stop_client:
        try:
            address = IPv4Address((args.robot or "").split("@")[-1])
        except ValueError:
            parser.error("Use a numeric --robot IPv4 address with --soft-stop-client.")
        if not args.soft_stop_client.is_file() or not os.access(args.soft_stop_client, os.X_OK):
            parser.error("Expected an executable soft stop client.")
        stop = [str(args.soft_stop_client.resolve()), str(address)]
    if not (WEB / "node_modules/three/build/three.module.min.js").is_file():
        parser.error("Run npm ci --prefix src/rl_locomotion/motor_panel/web first.")
    mapping = display_mapping(args.mapping) if args.robot or args.mapping else None
    if args.policy_trial:
        # A newly fitted local replay must never silently change the trial axes.
        mapping = ROOT / "sim/robots/d1_max/d1_max_display_mapping.yaml"
    if mapping:
        if not mapping.is_file():
            parser.error(f"Display mapping not found: {mapping}")
        print(f"Display mapping: {mapping}", flush=True)
    print("Loading D1 Max meshes...", flush=True)
    model = Model(mapping)
    telemetry = None
    try:
        preview = None
        if checkpoint:
            from rl_locomotion.motor_panel.policy_preview import PolicyPreview
            preview = PolicyPreview(checkpoint, model)
            print(f"Getup checkpoint: {checkpoint}", flush=True)
        telemetry = (Telemetry(model.names, args.robot, args.known_hosts,
                               allow_control=args.allow_control_request,
                               preview=preview,
                               topics=topics if all(topics) else None) if args.robot else None)
        panel = Panel(model, telemetry, stop, udp_endpoint=udp_endpoint, udp_jog=args.allow_udp_jog,
                      policy_trial=bool(args.policy_trial))
    except ValueError as exc:
        if telemetry:
            telemetry.close()
        parser.error(str(exc))
    try:
        with Server(args.port, panel) as server:
            url = f"http://127.0.0.1:{server.server_port}/"
            if args.policy_trial:
                output = "REAL 16-axis trials enabled. Independent fall protection required."
            elif args.allow_udp_jog:
                output = ("REAL UDP motor pulses enabled. Direction buttons send immediately after "
                          "handshake. No posture support or guaranteed braking.")
            elif udp_endpoint:
                output = "UDP handshake available. Whole-body control may transfer. No motor commands."
            elif all(topics):
                output = "ROS joint output configured. Physical motion is possible."
            else:
                output = "Hardware motion output disabled."
            print(f"Motor panel ready at {url}  |  {output}", flush=True)
            if args.allow_control_request:
                print("Manual HIGH-priority control and SDK settings enabled. "
                      "Control is not canceled and SDK settings are not restored on exit.",
                      flush=True)
            if not args.no_browser and (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
                webbrowser.open(url)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        panel.close()


if __name__ == "__main__":
    main()
