"""Check the wrist sensor independently of CAD assets and inference services."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from visual_grasping.configuration import camera_prompt, resolve_camera_model
from visual_grasping.sensors.gemini305 import Gemini305


@pytest.fixture
def config():
    """Turn off stochastic effects so each test can enable one at a time."""
    path = Path(__file__).resolve().parents[1] / "config/gemini305.yaml"
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["gemini305"]
    return dict(params, disparity_std_px_at_1280=0, edge_radius_px=0, dropout=0, block_dropout=0)


def calibration(width, height, focal=300):
    """Build centered pinhole intrinsics in pixels."""
    return np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])


def test_depth_encoding(config):
    """Quantize axial depth to millimeters and reserve zero for invalid samples."""
    z = np.array([[np.nan, np.inf, -1, 0, 0.039, 0.04, 0.0788, 1.0, 1.001]], dtype=np.float32)
    original = z.copy()
    depth = Gemini305(config).depth_mm(z, calibration(z.size, 1))
    assert depth.dtype == np.uint16
    np.testing.assert_array_equal(depth, [[0, 0, 0, 0, 0, 40, 79, 1000, 0]])
    np.testing.assert_array_equal(z, original)


def test_stereo_coverage(config):
    """Keep a smaller centered valid region inside the full color image."""
    z = np.full((400, 640), 0.3)
    depth = Gemini305(config).depth_mm(z, calibration(640, 400, 296.51))
    assert depth[200, 320] == 300
    assert depth[200, 32] == depth[200, 608] == 0
    assert depth[10, 320] == depth[390, 320] == 0
    assert depth[20, 40] == depth[380, 600] == 300


def test_depth_discontinuity(config):
    """Remove one pixel on each side of a jump without wrapping the image."""
    sensor = Gemini305(dict(config, edge_radius_px=1))
    z = np.array([[0.2, 0.2, 0.2, 0.4, 0.4, 0.4]])
    np.testing.assert_array_equal(sensor.depth_mm(z, calibration(6, 1)), [[200, 200, 0, 0, 400, 400]])


def test_disparity_error(config):
    """Check depth-squared noise growth, frame variation and replay by seed."""
    params = dict(config, disparity_std_px_at_1280=0.08)
    sensor = Gemini305(params)
    k = calibration(400, 240, 220)
    z = np.full((240, 400), 0.3)
    near = sensor.depth_mm(z, k)
    far = sensor.depth_mm(2 * z, k)
    np.testing.assert_array_equal(near, Gemini305(params).depth_mm(z, k))
    assert not np.array_equal(near, sensor.depth_mm(z, k))
    assert 3.4 < far.std() / near.std() < 4.4


@pytest.mark.parametrize("field", ["dropout", "block_dropout"])
def test_missing_depth(config, field):
    """Exercise both dropout paths on an image with partial blocks."""
    sensor = Gemini305({**config, field: 1.0})
    assert not sensor.depth_mm(np.full((29, 37), 0.2), calibration(37, 29)).any()


@pytest.mark.parametrize("bad", [
    {"baseline_m": 0}, {"min_depth_m": 1.1}, {"dropout": 1.5}, {"depth_fov_deg": [88, 0]},
    {"latency_ms": -1}, {"block_size_px": 0}, {"disparity_std_px_at_1280": float("nan")},
])
def test_invalid_parameters(config, bad):
    """Reject unusable sensor profiles at startup."""
    with pytest.raises(ValueError):
        Gemini305({**config, **bad})


def test_camera_selection_and_prompts():
    """Keep the physical viewpoint fixed for the ideal comparison."""
    simple = ET.fromstring("<mujoco/>")
    scene = ET.fromstring(
        '<mujoco><geom name="ctek_gemini305"/>'
        '<camera name="wrist_camera" resolution="1280 800" fovy="68"/></mujoco>'
    )
    row = {"text": "tin", "gemini305": {"pixel_uv": [288, 217]}}
    assert resolve_camera_model(simple, "auto") == "ideal"
    assert resolve_camera_model(scene, "auto") == "gemini305"
    assert resolve_camera_model(scene, "ideal") == "ideal"
    assert camera_prompt(row, simple) == {"text": "tin"}
    assert camera_prompt(row, scene) == {"pixel_uv": [576, 434]}
    assert row["gemini305"]["pixel_uv"] == [288, 217]
    with pytest.raises(ValueError):
        camera_prompt({"gemini305": {"pixel_uv": 42}}, scene)


def test_standalone_camera():
    """Check that the camera owns its optics and mesh without a flange transform."""
    folder = Path(__file__).resolve().parents[3] / "sim/sensors/gemini305"
    if not (folder / "camera.xml").is_file():
        pytest.skip("Optional Gemini 305 geometry has not been built.")
    cfg = yaml.safe_load((folder / "config.yaml").read_text(encoding="utf-8"))
    model = ET.parse(folder / "camera.xml").getroot()
    body = model.find("worldbody/body")
    assert body.get("pos") is None and body.get("euler") is None
    assert model.find(".//joint") is None
    assert (folder / model.find("asset/mesh").get("file")).resolve().is_relative_to(folder)
    assert (folder / model.find("asset/mesh").get("file")).is_file()
    camera = body.find("camera")
    assert camera.get("pos") == "0 0 0"
    assert list(map(int, camera.get("resolution").split())) == cfg["resolution"]
    assert float(camera.get("fovy")) == cfg["fovy_deg"]
    assert float(body.find("geom[@name='camera_housing']").get("mass")) == cfg["mass_kg"]
