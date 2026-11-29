"""config/tracker.yaml agrees with the parameter dataclasses and with the camera mount xacro."""

import pathlib
import re
import sys
from dataclasses import fields

import pytest

yaml = pytest.importorskip("yaml")

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from orion_follow.range_fusion import RangeParams  # noqa: E402
from orion_follow.tracker_logic import TrackerParams  # noqa: E402

CONFIG = PACKAGE_ROOT / "config" / "tracker.yaml"
XACRO = PACKAGE_ROOT / "urdf" / "camera_mount.urdf.xacro"
NODE_ONLY = {
    "tracks_topic", "lock_topic", "mode_topic", "position_topic", "status_topic", "scan_topic",
    "depth_topic", "camera_info_topic", "camera_frame", "status_rate_hz",
}  # fmt: skip


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(CONFIG.read_text())["tracker_node"]["ros__parameters"]


def test_every_dataclass_field_is_in_the_yaml_with_the_same_type_and_value(params):
    for cls in (TrackerParams, RangeParams):
        for f in fields(cls):
            assert f.name in params, f"{f.name} missing from tracker.yaml"
            # rclpy refuses to override an int parameter with a double and vice versa.
            assert type(params[f.name]) is type(f.default), f.name
            assert params[f.name] == pytest.approx(f.default), f.name


def test_yaml_has_no_unknown_keys(params):
    known = {f.name for cls in (TrackerParams, RangeParams) for f in fields(cls)} | NODE_ONLY | {"mount"}
    assert set(params) <= known


def test_mount_section_matches_the_xacro_defaults(params):
    mount = params["mount"]
    assert mount["parent_frame"] == "base_link"
    text = XACRO.read_text()
    macro = re.search(r'<xacro:macro name="orion_camera_mount"\s+params="(.*?)">', text, re.S).group(1)
    defaults = dict(re.findall(r"(\w+):=([-\w.]+)", macro))
    for key in ("x", "y", "z", "roll_deg", "pitch_down_deg", "yaw_left_deg", "color_offset_y"):
        assert float(defaults[key]) == pytest.approx(mount[key]), key


def test_default_mount_is_level_and_centred_on_the_mini_rover_body(params):
    mount = params["mount"]
    assert mount["roll_deg"] == mount["pitch_down_deg"] == mount["yaw_left_deg"] == 0.0
    assert mount["y"] == 0.0
    # mini_rover.urdf: body top z 0.090, front edge x 0.275, lidar at x 0.253, z 0.082.
    assert mount["z"] > 0.090
    assert mount["x"] < 0.253 < 0.275
    assert mount["parent_frame"] == "base_link"
