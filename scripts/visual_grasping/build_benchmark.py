"""Build all named layouts on the same Nova 5, wrist and gripper."""

import argparse
from pathlib import Path

import yaml

from scripts.nova5_tabletop.build_scene import SCENE_DIR, add_box, build_scene
from scripts.objects.library import add_instance
from scripts.robosuite_pick_place.build_scene import add_arena
from src.visual_grasping.visual_grasping.evaluation.protocol import (
    BENCHMARK_CONTACT_OPTIONS, base_frame_poses, layout_fingerprint, load_protocol, placement_xy, scene_path,
)


def position_table(table, setback):
    """Shift the workbench and return the dimensions of any separate arm pedestal.

    Keep the base at the world origin. If the near edge can no longer support
    the mount, trim only the unused near end to clear the pedestal by 20 mm.
    The work area and the far edge always move by the full setback in meters.
    """
    table["center_xy_m"][0] += setback
    near_edge = table["center_xy_m"][0] - table["size_m"][0] / 2
    pedestal_width = 0.16
    if near_edge <= -pedestal_width / 2:
        return None
    trim = max(0.0, pedestal_width / 2 + 0.02 - near_edge)
    table["size_m"][0] -= trim
    table["center_xy_m"][0] += trim / 2
    return pedestal_width, 0.20, table["height_m"]


def build_layout(spec, layout):
    """Create a validated MJCF scene with no changes to the stock regression layouts."""
    path = scene_path(spec, layout)
    path.parent.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load((SCENE_DIR / "config.yaml").read_text(encoding="utf-8"))
    arena = spec.get("arena")
    if arena is None and spec["scene"] != "nova5_tabletop":
        raise ValueError(f"Unsupported workbench: {spec['scene']}.")
    config["tool"] = "ctag2f120d"
    reference = arena["observe_rad"] if arena else config["benchmark_observe_rad"]
    config["observation_joints_rad"]["ctag2f120d"] = spec.get("observation_joints_rad", reference)
    setback = spec.get("base_setback_m", 0.0)
    pedestal = None if arena else position_table(config["table"], setback)
    poses = base_frame_poses(spec, {k: v["pose"] for k, v in spec["layouts"][layout].items()})

    def populate(root, destination):
        """Apply benchmark contact settings and add fixtures before movable bodies."""
        root.set("model", layout_fingerprint(spec, layout))
        root.find("option").attrib.update(BENCHMARK_CONTACT_OPTIONS)
        world = root.find("worldbody")
        if arena:
            add_arena(root, destination, arena, spec["assets"])
        else:
            if pedestal:
                add_box(world, "arm_pedestal", (0, 0, -pedestal[2] / 2), pedestal, (0.19, 0.24, 0.31, 1))
            add_box(world, "placement_marker", (0.415 + setback, -0.254, 0.00025),
                    (0.205, 0.18, 0.0005), (0.19, 0.52, 0.37, 1), contype="0", conaffinity="0")
        for key, item in spec["layouts"][layout].items():
            folder = Path(spec["collection"]) / key
            digest = spec["assets"]["objects"][key]["sha256"]
            add_instance(root, destination, folder, key, poses[key], digest)
            if "query" in item:
                placement_xy(root, item.get("zone"))

    build_scene(config, path, populate=populate, include_table=arena is None)
    print(f"Validated {path}")


def main():
    """Build one benchmark or both original phase-one suites."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--benchmark", help="Benchmark YAML stem.")
    args = parser.parse_args()
    for name in ([args.benchmark] if args.benchmark else ["robosuite_pick_place", "gso_tabletop"]):
        spec = load_protocol(name)
        for layout in spec["layouts"]:
            build_layout(spec, layout)


if __name__ == "__main__":
    main()
