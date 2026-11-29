"""tracker_node end to end over real ROS 2 topics (skipped without rclpy).

Runs tracker_node as a subprocess in a private ROS domain (localhost only) with config/tracker.yaml
and drives it from a probe node: the draft mount and lidar transforms on /tf_static, a lock on
the astronaut, synthetic Orion tracks of a person walking from 6 m to 2 m while moving sideways, and
(for the fused run) a matching /scan. The position error against the known path is measured twice:
monocular only (scan_topic ''), and with the lidar. Then the tracks stop and the status must go
TRACKING -> COASTING -> SEARCHING -> LOST with no stale position. Run with -s to see the numbers.
"""

import json
import math
import os
import pathlib
import random
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from geometry_msgs.msg import PointStamped, TransformStamped  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from follow_synthetic import HEIGHT, WIDTH, default_intrinsics, make_track, scan_of_people  # noqa: E402
from orion_follow import contract  # noqa: E402

TRACKER_YAML = PACKAGE_ROOT / "config" / "tracker.yaml"

LATCHED = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
SENSOR = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)

# The draft mount (config/tracker.yaml) and the mini rover lidar (mini_rover.urdf: LiDAR_joint at
# x 0.253, z 0.08166, scan link 0.0204 below). Both in base_link.
CAMERA_IN_BASE = (0.20, 0.0, 0.14)
LASER_IN_BASE = (0.253, 0.0, 0.08166 - 0.0204)

WALK_SECONDS = 6.0
TRACK_RATE_HZ = 15.0
SCAN_RATE_HZ = 10.0
TORSO_Z = 0.05  # torso centre above the camera; keeps shoulders and hips in the picture down to 2 m
TRUE_TORSO_M = 0.55  # the tracker's monocular prior is 0.5 m, so monocular alone is biased
NOISE_PX = 1.0


def walker_position(t):
    """Torso centre in camera_link t seconds after the walk starts: 6 m to 2 m, y from -1 m to +1 m."""
    s = min(max(t, 0.0), WALK_SECONDS) / WALK_SECONDS
    return 6.0 - 4.0 * s, -1.0 + 2.0 * s


BYSTANDER = (4.5, -1.8)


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
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = str(random.randint(120, 200))
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["PYTHONPATH"] = f"{PACKAGE_ROOT}{os.pathsep}{env.get('PYTHONPATH', '')}"
    env["OMP_NUM_THREADS"] = "4"
    return env


def transform(parent, child, xyz):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
    msg.transform.rotation.w = 1.0
    return msg


class Probe:
    """Publishes the fake world and records everything the tracker says."""

    def __init__(self, env):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=int(env["ROS_DOMAIN_ID"]))
        self.node = rclpy.create_node("tracker_probe", context=self.context)
        self.lock = threading.Lock()
        self.positions, self.statuses = [], []
        self.walk_start = None  # clock seconds when the walk begins
        self.tracks_on = False
        self.scan_on = False
        self.last_track_stamp = None
        self.rng = np.random.default_rng(7)
        self.intr = default_intrinsics()

        self.node.create_subscription(PointStamped, contract.POSITION_TOPIC, self._on_position, RELIABLE)
        self.node.create_subscription(String, contract.STATUS_TOPIC, self._on_status, RELIABLE)
        self.tracks_pub = self.node.create_publisher(String, contract.TRACKS_TOPIC, RELIABLE)
        self.lock_pub = self.node.create_publisher(String, contract.LOCK_TOPIC, RELIABLE)
        self.mode_pub = self.node.create_publisher(String, contract.MODE_TOPIC, LATCHED)
        self.scan_pub = self.node.create_publisher(LaserScan, contract.SCAN_TOPIC, SENSOR)
        self.broadcaster = StaticTransformBroadcaster(self.node)
        self.broadcaster.sendTransform(
            [
                transform("base_link", "camera_link", CAMERA_IN_BASE),
                transform("base_link", "laser", LASER_IN_BASE),
            ]
        )
        self.node.create_timer(1.0 / TRACK_RATE_HZ, self._publish_tracks)
        self.node.create_timer(1.0 / SCAN_RATE_HZ, self._publish_scan)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _on_position(self, msg):
        with self.lock:
            self.positions.append(
                {
                    "arrival": self.now(),
                    "stamp": contract.stamp_to_seconds(msg.header.stamp),
                    "frame": msg.header.frame_id,
                    "xyz": (msg.point.x, msg.point.y, msg.point.z),
                }
            )

    def _on_status(self, msg):
        with self.lock:
            self.statuses.append((self.now(), json.loads(msg.data)))

    def walker_now(self):
        if self.walk_start is None:
            return walker_position(0.0)
        return walker_position(self.now() - self.walk_start)

    def _publish_tracks(self):
        if not self.tracks_on:
            return
        stamp = self.now()
        wx, wy = walker_position(stamp - self.walk_start)
        tracks = [
            make_track(self.intr, 1, wx, wy, TORSO_Z, TRUE_TORSO_M, NOISE_PX, self.rng),
            make_track(self.intr, 2, BYSTANDER[0], BYSTANDER[1], TORSO_Z, TRUE_TORSO_M, NOISE_PX, self.rng),
        ]
        payload = {
            "stamp": stamp,
            "frame_id": contract.OPTICAL_FRAME,
            "width": WIDTH,
            "height": HEIGHT,
            "tracks": tracks,
        }
        self.last_track_stamp = stamp
        self.tracks_pub.publish(String(data=contract.encode(payload)))

    def _publish_scan(self):
        if not self.scan_on:
            return
        stamp = self.now()
        wx, wy = walker_position(stamp - self.walk_start)
        laser_in_camera = (LASER_IN_BASE[0] - CAMERA_IN_BASE[0], LASER_IN_BASE[1] - CAMERA_IN_BASE[1])
        ranges, angle_min, increment = scan_of_people([(wx, wy), BYSTANDER], laser_xy=laser_in_camera)
        msg = LaserScan()
        msg.header.frame_id = "laser"
        msg.header.stamp = contract.seconds_to_stamp(stamp, TimeMsg)
        msg.angle_min = float(angle_min)
        msg.angle_increment = float(increment)
        msg.angle_max = float(angle_min + increment * (len(ranges) - 1))
        msg.range_min = 0.1
        msg.range_max = 20.0
        msg.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(msg)

    def start_world(self, with_lidar):
        self.walk_start = self.now() + 0.2
        self.scan_on = with_lidar
        self.tracks_on = True

    def freeze(self):
        """Stop the tracks; the scan keeps showing the person where they stopped."""
        self.tracks_on = False
        self.walk_start = self.now() - WALK_SECONDS

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=3.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


class Tracker:
    """tracker_node as a subprocess plus a probe on the same private domain."""

    def __init__(self, env, **params):
        command = [sys.executable, "-m", "orion_follow.tracker_node", "--ros-args", "--params-file", str(TRACKER_YAML)]
        for name, value in params.items():
            command += ["-p", f"{name}:={value}"]
        self.process = subprocess.Popen(
            command, cwd=PACKAGE_ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        self.probe = Probe(env)
        assert wait_for(lambda: self.probe.statuses, 20.0), self.output_on_failure("tracker_node published no status")

    def output_on_failure(self, message):
        if self.process.poll() is None:
            self.process.terminate()
        try:
            out, _ = self.process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            out = ""
        return f"{message}\n--- tracker_node output ---\n{out}"

    def lock_on(self, track_id=1):
        probe = self.probe
        assert wait_for(lambda: probe.lock_pub.get_subscription_count() > 0, 10.0)
        probe.mode_pub.publish(String(data="FOLLOW"))
        payload = {"stamp": probe.now(), "track_id": track_id, "reason": "FOLLOW"}
        probe.lock_pub.publish(String(data=contract.encode(payload)))

    def close(self):
        """Stop the node with SIGINT, twice like terminal plus launch do. Returns (exit code, output)."""
        self.probe.close()
        if self.process.poll() is None:
            self.process.send_signal(2)
            time.sleep(0.2)
            if self.process.poll() is None:
                self.process.send_signal(2)
        try:
            out, _ = self.process.communicate(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.kill()
            out, _ = self.process.communicate(timeout=3)
        return self.process.returncode, out


def run_scenario(env, with_lidar):
    """Walk the person, then stop the tracks. Returns everything worth asserting on."""
    params = {} if with_lidar else {"scan_topic": "''"}
    tracker = Tracker(env, **params)
    probe = tracker.probe
    try:
        tracker.lock_on(1)
        status_start = len(probe.statuses)
        probe.start_world(with_lidar)
        walk_end = probe.walk_start + WALK_SECONDS
        assert wait_for(lambda: probe.now() > walk_end, WALK_SECONDS + 3.0, step=0.05)
        probe.freeze()
        stop_time = probe.now()
        last_track_stamp = probe.last_track_stamp
        # lost_s defaults to 3 s; give the status stream time to reach LOST and a bit beyond.
        reached = wait_for(
            lambda: any(s["state"] == "LOST" and at > stop_time for at, s in probe.statuses[status_start:]),
            8.0,
            step=0.05,
        )
        assert reached, tracker.output_on_failure("status never reached LOST after the tracks stopped")
        time.sleep(0.5)
        with probe.lock:
            positions = list(probe.positions)
            statuses = list(probe.statuses[status_start:])
    finally:
        exit_code, output = tracker.close()
    return {
        "positions": positions,
        "statuses": statuses,
        "walk_start": probe.walk_start,
        "walk_end": walk_end,
        "stop_time": stop_time,
        "last_track_stamp": last_track_stamp,
        "exit_code": exit_code,
        "output": output,
    }


def check_clean_exit(result):
    """SIGINT (as sent by Ctrl-C and by ros2 launch, which can arrive twice) ends the node cleanly."""
    assert result["exit_code"] == 0, result["output"]
    assert "Traceback" not in result["output"], result["output"]


def position_errors(result):
    """(t, true_range, horizontal error m, range error m) per position, t seconds into the walk."""
    rows = []
    for p in result["positions"]:
        t = p["stamp"] - result["walk_start"]
        if not 0.0 <= t <= WALK_SECONDS:
            continue
        tx, ty = walker_position(t)
        x, y, _ = p["xyz"]
        rows.append((t, math.hypot(tx, ty), math.hypot(x - tx, y - ty), math.hypot(x, y) - math.hypot(tx, ty)))
    return np.array(rows)


def summarise(label, result):
    rows = position_errors(result)
    settled = rows[rows[:, 0] > 2.0]
    stats = {
        "positions": len(rows),
        "median_err_m": float(np.median(rows[:, 2])),
        "settled_median_err_m": float(np.median(settled[:, 2])),
        "settled_p95_err_m": float(np.percentile(settled[:, 2], 95)),
        "settled_max_err_m": float(settled[:, 2].max()),
        "settled_median_range_err_m": float(np.median(settled[:, 3])),
        "settled_median_range_err_pct": float(np.median(settled[:, 3] / settled[:, 1]) * 100.0),
    }
    print(f"\n[{label}] " + json.dumps({k: round(v, 3) for k, v in stats.items()}))
    return stats


def check_position_hygiene(result, fresh_s=0.3):
    positions = result["positions"]
    assert positions, "no positions at all"
    for p in positions:
        assert p["frame"] == contract.CAMERA_FRAME
        assert p["arrival"] - p["stamp"] <= fresh_s + 0.1  # never published long after its image
    # no position once the tracks stopped plus the freshness window
    assert max(p["arrival"] for p in positions) <= result["stop_time"] + fresh_s + 0.1


def check_loss_sequence(result):
    states = [s["state"] for _, s in result["statuses"]]
    order = []
    for state in states:
        if not order or order[-1] != state:
            order.append(state)
    assert "TRACKING" in order
    after = order[order.index("TRACKING") :]
    assert after[-1] == "LOST"
    assert [s for s in after if s not in ("TRACKING",)][:1] == ["COASTING"], after
    allowed = {"TRACKING", "COASTING", "SEARCHING", "LOST"}
    assert set(after) <= allowed
    # timing: COASTING soon after the last image, LOST about lost_s (3 s) after it
    stop = result["last_track_stamp"]
    first_coast = min(t for t, s in result["statuses"] if s["state"] == "COASTING" and t > stop)
    first_lost = min(t for t, s in result["statuses"] if s["state"] == "LOST" and t > stop)
    assert 0.15 <= first_coast - stop <= 0.8, first_coast - stop
    assert 2.8 <= first_lost - stop <= 4.2, first_lost - stop
    # LOST reports no range
    lost = [s for _, s in result["statuses"] if s["state"] == "LOST"][-1]
    assert lost["range_m"] is None and lost["range_source"] == "none"


def check_status_stream(result):
    walking = [t for t, _ in result["statuses"] if result["walk_start"] <= t <= result["walk_end"]]
    rate = (len(walking) - 1) / (walking[-1] - walking[0])
    assert 8.0 <= rate <= 12.0, rate
    sample = result["statuses"][-1][1]
    for key in ("v", "stamp", "state", "track_id", "range_m", "range_sigma_m", "range_source", "bearing_rad", "age_s"):
        assert key in sample
    assert sample["v"] == 1


def test_monocular_only(domain_env):
    result = run_scenario(domain_env, with_lidar=False)
    stats = summarise("monocular only, true torso 0.55 m vs prior 0.5 m", result)
    check_position_hygiene(result)
    check_loss_sequence(result)
    check_status_stream(result)
    check_clean_exit(result)
    assert stats["positions"] >= 50
    # a 10% torso error is a 10% range error: the bias is expected, but it must stay about that size
    assert abs(stats["settled_median_range_err_pct"]) <= 15.0
    tracking = [s for _, s in result["statuses"] if s["state"] == "TRACKING"]
    assert {s["range_source"] for s in tracking} == {"monocular"}
    assert all(s["track_id"] == 1 for s in tracking)


def test_lidar_fused(domain_env):
    result = run_scenario(domain_env, with_lidar=True)
    stats = summarise("lidar fused", result)
    check_position_hygiene(result)
    check_loss_sequence(result)
    check_status_stream(result)
    check_clean_exit(result)
    assert stats["positions"] >= 50
    assert stats["settled_median_err_m"] <= 0.15
    assert stats["settled_p95_err_m"] <= 0.30
    tracking = [s for _, s in result["statuses"] if s["state"] == "TRACKING"]
    assert any(s["range_source"] in ("lidar", "fused") for s in tracking)
    assert all(s["track_id"] == 1 for s in tracking)
