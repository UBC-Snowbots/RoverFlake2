"""perception_node logic that needs neither ROS nor the Orion models."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from orion_follow import contract, perception_node
from orion_follow.perception_node import Timebase, gesture_commands, tracks_payload


def person(track_id, score=None, triggered=False, new_trigger=False):
    points = np.zeros((17, 3), dtype=np.float32)
    points[:, 0] = np.linspace(0.25, 0.75, 17)   # normalized x
    points[:, 1] = np.linspace(0.1, 0.9, 17)     # normalized y
    points[:, 2] = 0.8
    return SimpleNamespace(id=track_id, box=np.array([100.0, 50.0, 300.0, 450.0], dtype=np.float32), confidence=0.9123456,
                           points=points, score=score, triggered=triggered, new_trigger=new_trigger)


def test_timebase_starts_at_zero_and_restarts_on_backwards_stamp():
    clock = Timebase()
    assert clock.relative(1000.0) == (0.0, False)
    assert clock.relative(1000.5) == (0.5, False)
    assert clock.relative(1000.5) == (0.0 + 0.5, False)   # equal stamp is not a restart
    assert clock.relative(10.0) == (0.0, True)
    assert clock.relative(10.25) == (0.25, False)


def test_tracks_payload_matches_the_contract():
    payload = tracks_payload([person(3, score=0.4, triggered=True), person(4)], stamp=12.5, width=640, height=480)
    message = contract.decode(contract.encode(payload))   # round trip through the shared helpers
    assert message["v"] == 1 and message["stamp"] == 12.5
    assert message["frame_id"] == contract.OPTICAL_FRAME == "camera_color_optical_frame"
    assert (message["width"], message["height"]) == (640, 480)
    first, second = message["tracks"]
    assert first["id"] == 3 and first["gesture_active"] is True and first["gesture_score"] == 0.4
    assert first["box"] == [100.0, 50.0, 300.0, 450.0]
    assert first["score"] == pytest.approx(0.9123, abs=1e-4)
    assert len(first["keypoints"]) == 17 and all(len(k) == 3 for k in first["keypoints"])
    assert first["keypoints"][0] == [160.0, 48.0, 0.8]       # 0.25 * 640, 0.1 * 480
    assert first["keypoints"][16] == [480.0, 432.0, 0.8]     # 0.75 * 640, 0.9 * 480
    assert second["id"] == 4 and second["gesture_active"] is False and second["gesture_score"] == 0.0


def test_empty_frame_still_produces_a_message():
    payload = tracks_payload([], stamp=1.0, width=640, height=480)
    assert contract.decode(contract.encode(payload))["tracks"] == []


def test_commands_only_on_trigger_edges():
    people = [person(1, 0.9, triggered=True, new_trigger=True), person(2, 0.9, triggered=True), person(3)]
    assert gesture_commands(people, stamp=7.25) == [{"stamp": 7.25, "command": "FOLLOW", "source": "gesture", "track_id": 1}]
    assert gesture_commands([person(2, 0.9, triggered=True)], stamp=7.3) == []
    command = contract.decode(contract.encode(gesture_commands(people, 7.25)[0]))
    assert command["command"] in contract.COMMANDS and command["source"] in contract.COMMAND_SOURCES


def test_model_resolution_order(tmp_path, monkeypatch):
    checkout = tmp_path / "orion"
    (checkout / "models" / perception_node.POSE_DIR).mkdir(parents=True)
    monkeypatch.setattr(perception_node, "ensure_orion_on_path", lambda: checkout)
    for variable in (perception_node.POSE_ENV, perception_node.MODELS_ENV):
        monkeypatch.delenv(variable, raising=False)
    pose = perception_node.POSE_DIR
    assert perception_node.resolve_model("", perception_node.POSE_ENV, pose) == str(checkout / "models" / pose)

    shared = tmp_path / "shared"
    (shared / pose).mkdir(parents=True)
    monkeypatch.setenv(perception_node.MODELS_ENV, str(shared))
    assert perception_node.resolve_model("", perception_node.POSE_ENV, pose) == str(shared / pose)

    single = tmp_path / "single.torchscript"
    single.write_bytes(b"x")
    monkeypatch.setenv(perception_node.POSE_ENV, str(single))
    assert perception_node.resolve_model("", perception_node.POSE_ENV, pose) == str(single)

    explicit = tmp_path / "explicit"
    explicit.mkdir()
    assert perception_node.resolve_model(str(explicit), perception_node.POSE_ENV, pose) == str(explicit)


def test_missing_model_names_every_place_searched(tmp_path, monkeypatch):
    monkeypatch.setattr(perception_node, "ensure_orion_on_path", lambda: tmp_path)
    monkeypatch.delenv(perception_node.POSE_ENV, raising=False)
    monkeypatch.setenv(perception_node.MODELS_ENV, str(tmp_path / "nowhere"))
    with pytest.raises(RuntimeError) as error:
        perception_node.resolve_model("/no/such/model", perception_node.POSE_ENV, perception_node.POSE_DIR)
    message = str(error.value)
    assert "/no/such/model" in message and str(tmp_path / "nowhere") in message and str(tmp_path / "models") in message


def test_orion_home_must_contain_orion_bench(tmp_path, monkeypatch):
    monkeypatch.setenv(perception_node.HOME_ENV, str(tmp_path))
    with pytest.raises(RuntimeError, match="orion_bench"):
        perception_node.ensure_orion_on_path()


def test_orion_home_is_put_on_sys_path(tmp_path, monkeypatch):
    (tmp_path / "orion_bench").mkdir()
    (tmp_path / "orion_bench" / "__init__.py").write_text("")
    monkeypatch.setenv(perception_node.HOME_ENV, str(tmp_path))
    monkeypatch.setattr(sys, "path", list(sys.path))
    assert perception_node.ensure_orion_on_path() == Path(tmp_path).resolve()
    assert str(Path(tmp_path).resolve()) in sys.path
