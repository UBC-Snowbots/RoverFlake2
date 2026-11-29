"""mission_node end to end over real ROS 2 topics (skipped without rclpy).

Starts mission_node and send_command as separate processes in a private ROS domain (localhost only),
and watches the outputs with a test node. The package is run from its source directory, so no colcon
build is needed.
"""

import json
import os
import pathlib
import random
import subprocess
import sys
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import PointStamped, PoseStamped  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from orion_follow import contract  # noqa: E402

MISSION_YAML = PACKAGE_ROOT / "config" / "mission.yaml"
POSITION_STAMP = (1234, 500_000_000)  # a fixed fake image time, to check the stamp is carried through

LATCHED = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
EVENTS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=20)


def wait_for(predicate, timeout=6.0, step=0.02):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(step)
    return predicate()


@pytest.fixture(scope="module")
def domain_env():
    """A private DDS domain, so other ROS processes on the machine cannot interfere."""
    domain = random.randint(120, 200)
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(domain)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["PYTHONPATH"] = f"{PACKAGE_ROOT}{os.pathsep}{env.get('PYTHONPATH', '')}"
    return domain, env


class Probe:
    """A test node that records every output of mission_node and can publish fake inputs."""

    def __init__(self, domain):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node("mission_probe", context=self.context)
        self.modes, self.locks, self.come_goals, self.handoffs = [], [], [], []
        self.lock = threading.Lock()
        self.node.create_subscription(String, "/astronaut/mode", lambda m: self._add(self.modes, m.data), LATCHED)
        self.node.create_subscription(String, "/astronaut/lock", lambda m: self._add(self.locks, json.loads(m.data)), EVENTS)
        self.node.create_subscription(PoseStamped, "/astronaut/come_goal", lambda m: self._add(self.come_goals, m), EVENTS)
        self.node.create_subscription(String, "/arm/handoff_request", lambda m: self._add(self.handoffs, json.loads(m.data)), EVENTS)
        self.position_pub = self.node.create_publisher(PointStamped, "/astronaut/position", EVENTS)
        self.status_pub = self.node.create_publisher(String, "/astronaut/follow_status", EVENTS)
        self.orion_pub = self.node.create_publisher(String, "/orion/command", EVENTS)
        self.position_xyz = None  # publish a fake position at 20 Hz while this is set
        self.node.create_timer(0.05, self._publish_position)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _add(self, store, item):
        with self.lock:
            store.append(item)

    def snapshot(self, store):
        with self.lock:
            return list(store)

    def _publish_position(self):
        if self.position_xyz is None:
            return
        msg = PointStamped()
        msg.header.frame_id = "camera_link"
        msg.header.stamp.sec, msg.header.stamp.nanosec = POSITION_STAMP
        msg.point.x, msg.point.y, msg.point.z = self.position_xyz
        self.position_pub.publish(msg)

    def publish_status(self, state, range_m=None, track_id=None):
        payload = {"stamp": 0.0, "state": state, "track_id": track_id, "range_m": range_m}
        self.status_pub.publish(String(data=contract.encode(payload)))

    def late_latched_mode(self, timeout=3.0):
        """Subscribe now, as a node starting later would, and return the first mode it receives."""
        received = []
        sub = self.node.create_subscription(String, "/astronaut/mode", lambda m: received.append(m.data), LATCHED)
        wait_for(lambda: received, timeout)
        self.node.destroy_subscription(sub)
        return received[0] if received else None

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=3.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


class Mission:
    """mission_node as a subprocess plus a probe on the same private domain."""

    def __init__(self, domain, env, **params):
        self.env = env
        command = [sys.executable, "-m", "orion_follow.mission_node", "--ros-args", "--params-file", str(MISSION_YAML)]
        for name, value in params.items():
            command += ["-p", f"{name}:={value}"]
        self.process = subprocess.Popen(
            command, cwd=PACKAGE_ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        self.probe = Probe(domain)
        assert wait_for(lambda: self.probe.modes, 15.0), self.output_on_failure("mission_node did not publish a mode")

    def output_on_failure(self, message):
        if self.process.poll() is None:
            self.process.terminate()
        try:
            out, _ = self.process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            out = ""
        return f"{message}\n--- mission_node output ---\n{out}"

    def send(self, command, *extra, timeout=30):
        result = subprocess.run(
            [sys.executable, "-m", "orion_follow.send_command", command, "--timeout", "15", *extra],
            cwd=PACKAGE_ROOT,
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        assert result.returncode == 0, f"send_command failed: {result.stdout}{result.stderr}"
        return result

    def modes(self):
        return self.probe.snapshot(self.probe.modes)

    def wait_mode(self, mode, timeout=6.0):
        return wait_for(lambda: self.modes() and self.modes()[-1] == mode, timeout)

    def close(self):
        self.probe.close()
        if self.process.poll() is None:
            self.process.terminate()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()


@pytest.fixture
def mission(domain_env):
    domain, env = domain_env
    # a short debounce keeps the tests quick; every other value comes from config/mission.yaml
    stack = Mission(domain, env, debounce_s=0.3)
    yield stack
    stack.close()


def test_startup_publishes_idle_and_late_subscriber_gets_it(mission):
    assert mission.modes() == ["IDLE"]
    assert mission.probe.late_latched_mode() == "IDLE"


def test_follow_from_send_command_sets_mode_and_lock(mission):
    result = mission.send("follow", "--track-id", "3", "--source", "gesture")
    assert "sent FOLLOW" in result.stdout
    assert mission.wait_mode("FOLLOW")
    assert wait_for(lambda: mission.probe.locks)
    lock = mission.probe.snapshot(mission.probe.locks)[0]
    assert lock["v"] == 1 and lock["track_id"] == 3 and lock["reason"] == "FOLLOW"
    assert isinstance(lock["stamp"], float)
    assert mission.modes() == ["IDLE", "FOLLOW"]  # published once per change
    # a node that starts after the change still learns the mode (latched)
    assert mission.probe.late_latched_mode() == "FOLLOW"


def test_follow_without_track_id_locks_with_null_id(mission):
    mission.send("FOLLOW")
    assert wait_for(lambda: mission.probe.locks)
    assert mission.probe.snapshot(mission.probe.locks)[0]["track_id"] is None


def test_orion_command_topic_is_handled(mission):
    probe = mission.probe
    assert wait_for(lambda: probe.orion_pub.get_subscription_count() > 0)
    payload = {"stamp": 1.0, "command": "FOLLOW", "source": "gesture", "track_id": 5}
    probe.orion_pub.publish(String(data=contract.encode(payload)))
    assert mission.wait_mode("FOLLOW")
    assert wait_for(lambda: probe.locks)
    assert probe.snapshot(probe.locks)[0]["track_id"] == 5


def test_stay_and_cancel(mission):
    mission.send("FOLLOW", "--track-id", "3", "--source", "gesture")
    assert mission.wait_mode("FOLLOW")
    mission.send("STAY")
    assert mission.wait_mode("STAY")
    assert len(mission.probe.locks) == 1  # STAY does not touch the lock
    mission.send("CANCEL")
    assert mission.wait_mode("IDLE")
    assert wait_for(lambda: len(mission.probe.locks) == 2)
    release = mission.probe.snapshot(mission.probe.locks)[1]
    assert release["reason"] == "RELEASE" and release["track_id"] is None
    assert mission.modes() == ["IDLE", "FOLLOW", "STAY", "IDLE"]


def test_come_publishes_goal_from_fake_position_and_finishes_on_arrival(mission):
    probe = mission.probe
    probe.position_xyz = (4.0, -0.5, 0.0)
    time.sleep(0.4)  # let positions arrive
    mission.send("COME")
    assert mission.wait_mode("COME")
    assert wait_for(lambda: probe.come_goals)
    time.sleep(0.5)
    goals = probe.snapshot(probe.come_goals)
    assert len(goals) == 1  # published once, although positions keep arriving
    goal = goals[0]
    assert goal.header.frame_id == "camera_link"
    assert (goal.header.stamp.sec, goal.header.stamp.nanosec) == POSITION_STAMP
    assert (goal.pose.position.x, goal.pose.position.y, goal.pose.position.z) == (4.0, -0.5, 0.0)
    assert goal.pose.orientation.w == 1.0
    # the driving side closes in; the tracker reports the range
    probe.publish_status("TRACKING", range_m=1.9, track_id=1)
    assert mission.wait_mode("STAY")
    assert mission.modes() == ["IDLE", "COME", "STAY"]


def test_come_is_rejected_without_a_fresh_position(mission):
    mission.send("COME")
    time.sleep(0.5)
    assert mission.modes() == ["IDLE"]
    assert mission.probe.snapshot(mission.probe.come_goals) == []


def test_fetch_and_give_publish_handoff_requests(mission):
    probe = mission.probe
    probe.position_xyz = (2.5, 0.75, 0.1)
    time.sleep(0.4)
    mission.send("FETCH")
    assert mission.wait_mode("FETCH")
    assert wait_for(lambda: probe.handoffs)
    fetch = probe.snapshot(probe.handoffs)[0]
    assert fetch["v"] == 1 and fetch["action"] == "FETCH"
    assert fetch["astronaut_pose"] == {
        "x": 2.5,
        "y": 0.75,
        "z": 0.1,
        "frame_id": "camera_link",
        "stamp": POSITION_STAMP[0] + POSITION_STAMP[1] * 1e-9,
    }
    # the astronaut disappears: GIVE carries a null position
    probe.position_xyz = None
    time.sleep(0.8)  # past pose_fresh_s
    mission.send("GIVE")
    assert mission.wait_mode("GIVE")
    assert wait_for(lambda: len(probe.handoffs) == 2)
    give = probe.snapshot(probe.handoffs)[1]
    assert give["action"] == "GIVE" and give["astronaut_pose"] is None


def test_debounce_drops_a_repeated_command(mission):
    probe = mission.probe
    assert wait_for(lambda: probe.orion_pub.get_subscription_count() > 0)
    payload = contract.encode({"stamp": 1.0, "command": "FOLLOW", "source": "gesture", "track_id": 5})
    for _ in range(3):
        probe.orion_pub.publish(String(data=payload))
    assert mission.wait_mode("FOLLOW")
    time.sleep(0.2)
    assert len(probe.snapshot(probe.locks)) == 1


def test_bad_messages_are_dropped_and_the_node_survives(mission):
    probe = mission.probe
    assert wait_for(lambda: probe.orion_pub.get_subscription_count() > 0)
    for text in ("not json", '{"v":2,"command":"FOLLOW"}', '{"v":1,"command":"DANCE"}', '{"v":1}'):
        probe.orion_pub.publish(String(data=text))
    time.sleep(0.5)
    assert mission.process.poll() is None
    assert mission.modes() == ["IDLE"]
    mission.send("STAY")
    assert mission.wait_mode("STAY")


def test_lost_target_falls_back_to_stay_and_releases(domain_env):
    domain, env = domain_env
    stack = Mission(domain, env, debounce_s=0.3, lost_hold_s=1.0, status_stale_s=0.5)
    try:
        stack.send("FOLLOW", "--track-id", "3", "--source", "gesture")
        assert stack.wait_mode("FOLLOW")
        # no tracker is running: no status and no position, so the target counts as lost
        assert stack.wait_mode("STAY", timeout=8.0)
        assert wait_for(lambda: len(stack.probe.locks) == 2)
        assert stack.probe.snapshot(stack.probe.locks)[1]["reason"] == "RELEASE"
    finally:
        stack.close()


def test_send_command_fails_cleanly_without_a_subscriber(domain_env):
    _, env = domain_env
    result = subprocess.run(
        [sys.executable, "-m", "orion_follow.send_command", "STAY", "--timeout", "0.5"],
        cwd=PACKAGE_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert result.returncode == 1
    assert "no subscriber" in result.stderr


def test_send_command_rejects_unknown_commands(domain_env):
    _, env = domain_env
    result = subprocess.run(
        [sys.executable, "-m", "orion_follow.send_command", "DANCE"],
        cwd=PACKAGE_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert result.returncode == 2
    assert "invalid choice" in result.stderr
