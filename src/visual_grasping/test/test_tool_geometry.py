"""Check tool-dependent geometry with and without the optional vendor CAD."""

import math
from pathlib import Path
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from visual_grasping.configuration import camera_prompt
from visual_grasping.interfaces import Observation, TargetSelected
from visual_grasping.perception.grasp_generation import anygrasp
from visual_grasping.tool_geometry import (
    gap_for_position, library_directory, pad_center, position_for_gap, tool_dimensions,
)


@pytest.mark.parametrize("gap", [0.0, 0.013, 0.040, 0.074, 0.120])
def test_parallel_linkage(gap):
    """Check jaw separation and extension against the 65 mm carrier circle."""
    tool = dict(max_gap_m=0.120, link_radius_m=0.065, open_angle_rad=math.asin(53.5 / 65),
                finger_sweep_center_m=np.array([0.0, 0.0, 0.2794]))
    angle = position_for_gap(tool, gap)
    assert gap_for_position(tool, angle) == pytest.approx(gap)
    rise = math.sqrt(0.065**2 - (gap / 2 - 0.0065)**2)
    assert pad_center(tool, gap)[2] == pytest.approx(0.2144 + rise)
    assert library_directory("libraries", tool) == Path("libraries/ctag2f120d")


def test_linear_tool():
    """Keep the original sliding fixture's coordinates and library layout."""
    tool = dict(max_gap_m=0.074, finger_sweep_center_m=np.array([0.0, 0.0, 0.102]))
    assert position_for_gap(tool, 0.012) == pytest.approx(0.031)
    assert gap_for_position(tool, 0.031) == pytest.approx(0.012)
    assert pad_center(tool, 0.012)[2] == pytest.approx(0.102)
    assert library_directory("libraries", tool) == Path("libraries")


def test_camera_prompt():
    """Select one query for the active camera without mutating the source row."""
    row = {"name": "cube", "text": "red cube", "gemini305": {"pixel_uv": [280, 260]}}
    camera = ET.fromstring('<body><geom name="ctek_gemini305"/></body>')
    assert camera_prompt(row, camera) == {"name": "cube", "pixel_uv": [280, 260]}
    assert camera_prompt(row, None) == {"name": "cube", "text": "red cube"}
    assert "gemini305" in row


def test_generated_tool():
    """Verify the camera-free gripper and its actuator limits when available."""
    path = Path(__file__).resolve().parents[3] / "sim/robots/ctag2f120d/tool.xml"
    if not path.is_file():
        pytest.skip("Optional CTAG2F120D assembly has not been built.")
    root = ET.parse(path).getroot()
    tool = tool_dimensions(root)
    limits = np.fromstring(root.find("actuator/position").get("ctrlrange"), sep=" ")
    assert gap_for_position(tool, limits[0]) == pytest.approx(tool["max_gap_m"])
    assert gap_for_position(tool, limits[1]) == pytest.approx(tool["min_gap_m"], abs=1e-8)
    assert tool["link_radius_m"] == pytest.approx(0.065)
    assert root.find(".//camera") is None
    assert root.find(".//geom[@name='camera_housing']") is None
    assert root.find(".//geom[@name='camera_bracket']") is not None
    assert root.find("asset/mesh[@name='ctek_gemini305']") is None


@pytest.mark.parametrize("with_depth", [True, False])
def test_anygrasp_insertion(monkeypatch, with_depth):
    """Use each proposed gap for tip depth and preserve old jaw-center replies."""
    tool = dict(max_gap_m=0.120, min_gap_m=0.0, link_radius_m=0.065,
                open_angle_rad=math.asin(53.5 / 65), finger_depth_m=0.065,
                finger_sweep_center_m=np.array([0.0, 0.0, 0.2794]),
                mount_tcp_m=np.array([0.0, 0.0, 0.295]))
    frame = Observation(np.zeros((10, 10, 3), dtype=np.uint8), np.ones((10, 10)),
                        np.eye(3), 0, "camera", "world", np.eye(4))
    selected = TargetSelected(image_mask=np.ones((10, 10), dtype=bool))
    reply = dict(poses_base64=anygrasp._encode(np.stack([np.eye(4)] * 2)),
                 scores_base64=anygrasp._encode(np.array([0.9, 0.8])),
                 widths_base64=anygrasp._encode(np.array([0.120, 0.013])))
    if with_depth:
        reply["depths_base64"] = anygrasp._encode(np.full(2, 0.02))
    monkeypatch.setattr(anygrasp, "healthy", Mock(return_value=True))
    monkeypatch.setattr(anygrasp, "_request", Mock(return_value=reply))
    results = anygrasp.AnyGrasp({}, tool).generate(selected, frame)
    expected = [0.03118, 0.0031] if with_depth else [0.0, 0.0]
    assert [g.pose[0, 3] for g in results] == pytest.approx(expected, abs=1e-5)
