"""perception_node end to end over real ROS 2 topics with a stubbed pipeline (skipped without rclpy)."""
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import QoSProfile, QoSReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from orion_follow import contract  # noqa: E402
from orion_follow.perception_node import PerceptionNode  # noqa: E402

WIDTH, HEIGHT = 64, 48


def make_person(track_id, new_trigger=False, triggered=False):
    points = np.full((17, 3), 0.5, dtype=np.float32)
    return SimpleNamespace(id=track_id, box=np.array([8.0, 6.0, 40.0, 44.0], dtype=np.float32), confidence=0.8, points=points,
                           score=0.5, triggered=triggered, new_trigger=new_trigger)


class StubPipeline:
    """Returns scripted people per call; optionally slow, to exercise dropping."""

    def __init__(self, script, delay=0.0):
        self.script, self.delay, self.calls, self.resets = script, delay, [], 0
        self.last_pose_ms = 1.0
        self.last_classifier_ms = 0.5

    def step(self, frame, timestamp):
        assert frame.shape == (HEIGHT, WIDTH, 3) and frame.dtype == np.uint8
        self.calls.append(timestamp)
        time.sleep(self.delay)
        people = self.script(len(self.calls))
        return people, [p.id for p in people if p.triggered]

    def reset(self):
        self.resets += 1


class Harness:
    def __init__(self, pipeline, **parameters):
        self.context = Context()
        rclpy.init(context=self.context)
        suffix = f"{os.getpid()}_{id(self) & 0xffff:x}"
        self.image_topic, self.tracks_topic, self.command_topic = (f"/orion_test_{suffix}/{n}" for n in ("image", "tracks", "command"))
        overrides = [Parameter("image_topic", value=self.image_topic), Parameter("tracks_topic", value=self.tracks_topic),
                     Parameter("command_topic", value=self.command_topic), Parameter("stats_period_s", value=0.5)]
        overrides += [Parameter(key, value=value) for key, value in parameters.items()]
        self.node = rclpy.create_node("perception_node_under_test", context=self.context, parameter_overrides=overrides)
        self.perception = PerceptionNode(self.node, pipeline=pipeline)
        self.tracks, self.commands = [], []
        qos = QoSProfile(depth=50, reliability=QoSReliabilityPolicy.RELIABLE)
        self.node.create_subscription(String, self.tracks_topic, lambda m: self.tracks.append(contract.decode(m.data)), qos)
        self.node.create_subscription(String, self.command_topic, lambda m: self.commands.append(contract.decode(m.data)), qos)
        self.publisher = self.node.create_publisher(Image, self.image_topic, QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin, daemon=True)
        self.spinner.start()
        self.perception.start()

    def wait_for_subscriber(self):
        deadline = time.monotonic() + 10
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.02)
        assert self.publisher.get_subscription_count() > 0

    def send(self, stamp_seconds, width=WIDTH, height=HEIGHT, encoding="rgb8"):
        message = Image()
        message.header.stamp.sec = int(stamp_seconds)
        message.header.stamp.nanosec = int(round((stamp_seconds % 1) * 1e9))
        message.header.frame_id = "ignored"
        message.width, message.height, message.encoding, message.step = width, height, encoding, width * 3
        message.data = np.full((height, width, 3), 7, dtype=np.uint8).tobytes()
        self.publisher.publish(message)

    def wait_until(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert condition()

    def close(self):
        self.perception.stop()
        self.executor.shutdown()
        self.spinner.join(timeout=5)
        self.node.destroy_node()
        self.context.try_shutdown()


@pytest.fixture
def harness():
    created = []

    def make(pipeline, **parameters):
        created.append(Harness(pipeline, **parameters))
        return created[-1]

    yield make
    for item in created:
        item.close()


def test_publishes_tracks_for_every_frame_and_follow_on_the_edge(harness):
    def script(call):
        if call == 1:
            return []                                              # nobody in view: still a message
        if call == 2:
            return [make_person(5)]
        if call == 3:
            return [make_person(5, new_trigger=True, triggered=True)]
        return [make_person(5, triggered=True)]                    # still active, no new command

    h = harness(StubPipeline(script))
    h.wait_for_subscriber()
    for index in range(4):
        h.send(100.0 + index * 0.25)
        h.wait_until(lambda n=index + 1: len(h.tracks) >= n)       # paced, so nothing is dropped
    assert [t["stamp"] for t in h.tracks] == [100.0, 100.25, 100.5, 100.75]
    assert all(t["frame_id"] == contract.OPTICAL_FRAME and (t["width"], t["height"]) == (WIDTH, HEIGHT) for t in h.tracks)
    assert [len(t["tracks"]) for t in h.tracks] == [0, 1, 1, 1]
    assert [t["tracks"][0]["gesture_active"] for t in h.tracks[2:]] == [True, True]
    h.wait_until(lambda: len(h.commands) >= 1)
    time.sleep(0.3)
    assert len(h.commands) == 1
    assert h.commands[0] == {"v": 1, "stamp": 100.5, "command": "FOLLOW", "source": "gesture", "track_id": 5}
    assert h.perception.pipeline.calls == [0.0, 0.25, 0.5, 0.75]   # timestamps are relative to the first frame


def test_slow_pipeline_drops_frames_and_keeps_the_latest(harness):
    h = harness(StubPipeline(lambda call: [], delay=0.3))
    h.wait_for_subscriber()
    for index in range(10):
        h.send(200.0 + index * 0.01)
        time.sleep(0.01)
    h.wait_until(lambda: h.tracks and h.tracks[-1]["stamp"] == pytest.approx(200.09))
    assert len(h.tracks) <= 3                                      # not 10: the backlog was dropped
    assert h.perception._dropped >= 7


def test_max_rate_limits_processing(harness):
    h = harness(StubPipeline(lambda call: []), max_rate_hz=5.0)
    h.wait_for_subscriber()
    start = time.monotonic()
    index = 0
    while time.monotonic() - start < 1.0:                          # offer about 100 frames/s for one second
        h.send(300.0 + index * 0.01)
        index += 1
        time.sleep(0.01)
    time.sleep(0.3)
    assert 3 <= len(h.tracks) <= 7


def test_backwards_stamp_resets_the_pipeline(harness):
    pipeline = StubPipeline(lambda call: [])
    h = harness(pipeline)
    h.wait_for_subscriber()
    h.send(500.0)
    h.wait_until(lambda: len(h.tracks) >= 1)
    h.send(10.0)
    h.wait_until(lambda: len(h.tracks) >= 2)
    assert pipeline.resets == 1 and pipeline.calls == [0.0, 0.0]


def test_zero_stamp_is_dropped(harness):
    h = harness(StubPipeline(lambda call: []))
    h.wait_for_subscriber()
    h.send(0.0)
    h.send(1.0)
    h.wait_until(lambda: len(h.tracks) >= 1)
    assert [t["stamp"] for t in h.tracks] == [1.0]


def test_pipeline_error_is_reported_and_stops_the_worker(harness):
    def explode(call):
        raise ValueError("model produced nonfinite predictions")

    failures = []
    pipeline = StubPipeline(explode)
    h = harness(pipeline)
    h.perception.on_failure = lambda: failures.append(True)
    h.wait_for_subscriber()
    h.send(1.0)
    h.wait_until(lambda: failures)
    assert h.perception.failed and h.tracks == []
