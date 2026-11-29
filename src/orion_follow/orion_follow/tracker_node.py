"""tracker_node: turns Orion tracks into the astronaut's position in camera_link.

Inputs:   /orion/tracks, /astronaut/lock, /astronaut/mode, optionally /scan (needs TF),
          an aligned depth image and the colour camera_info.
Outputs:  /astronaut/position (only while TRACKING and fresh), /astronaut/follow_status (10 Hz).

All decisions live in tracker_logic.FollowTracker; this file only converts messages and
runs the 10 Hz status timer. Every parameter of TrackerParams and RangeParams is a ROS
parameter of the same name (see config/tracker.yaml).
"""

import signal
import threading
from dataclasses import fields

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PointStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from . import contract
from .geometry import quaternion_to_matrix, scan_to_points, transform_points
from .range_fusion import DepthFrame, RangeParams
from .tracker_logic import FollowTracker, TrackerParams

RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
LATCHED = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def _declare_dataclass(node, cls):
    """Declare every field of a params dataclass as a ROS parameter and build the instance."""
    values = {}
    for f in fields(cls):
        node.declare_parameter(f.name, f.default)
        values[f.name] = node.get_parameter(f.name).value
    return cls(**values)


class TrackerNode(Node):
    def __init__(self):
        super().__init__("tracker_node")
        self.declare_parameter("tracks_topic", contract.TRACKS_TOPIC)
        self.declare_parameter("lock_topic", contract.LOCK_TOPIC)
        self.declare_parameter("mode_topic", contract.MODE_TOPIC)
        self.declare_parameter("position_topic", contract.POSITION_TOPIC)
        self.declare_parameter("status_topic", contract.STATUS_TOPIC)
        self.declare_parameter("scan_topic", contract.SCAN_TOPIC)  # "" disables the lidar
        self.declare_parameter("depth_topic", "")  # aligned depth, 16UC1 mm or 32FC1 m; "" disables
        self.declare_parameter("camera_info_topic", "")  # colour CameraInfo; "" = use the FOV params
        self.declare_parameter("camera_frame", contract.CAMERA_FRAME)
        self.declare_parameter("status_rate_hz", 10.0)
        tracker_params = _declare_dataclass(self, TrackerParams)
        range_params = _declare_dataclass(self, RangeParams)
        self._logic = FollowTracker(tracker_params, range_params)
        self._camera_frame = self.get_parameter("camera_frame").value
        self._last_disagree = 0
        self._lidar_tf_ok = None  # None until the first scan; then True or False
        self._depth_encoding_warned = False
        self._camera_info_set = False

        self._position_pub = self.create_publisher(PointStamped, self.get_parameter("position_topic").value, RELIABLE)
        self._status_pub = self.create_publisher(String, self.get_parameter("status_topic").value, RELIABLE)
        self.create_subscription(String, self.get_parameter("tracks_topic").value, self._on_tracks, RELIABLE)
        self.create_subscription(String, self.get_parameter("lock_topic").value, self._on_lock, RELIABLE)
        self.create_subscription(String, self.get_parameter("mode_topic").value, self._on_mode, LATCHED)

        scan_topic = self.get_parameter("scan_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        info_topic = self.get_parameter("camera_info_topic").value
        if scan_topic:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)
        if depth_topic:
            self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        if info_topic:
            self.create_subscription(CameraInfo, info_topic, self._on_camera_info, qos_profile_sensor_data)

        self.create_timer(1.0 / self.get_parameter("status_rate_hz").value, self._publish_status)
        self.get_logger().info(
            "tracker_node up: lidar=%s depth=%s camera_info=%s (monocular is always on)"
            % (scan_topic or "off", depth_topic or "off", info_topic or "FOV params")
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ inputs

    def _decode(self, msg, what):
        try:
            return contract.decode(msg.data)
        except ValueError as exc:  # includes json.JSONDecodeError
            self.get_logger().warning(f"ignoring bad {what} message: {exc}", throttle_duration_sec=5.0)
            return None

    def _on_tracks(self, msg):
        payload = self._decode(msg, "tracks")
        if payload is None:
            return
        try:
            stamp, width, height, tracks = payload["stamp"], payload["width"], payload["height"], payload["tracks"]
        except KeyError as exc:
            self.get_logger().warning(f"tracks message lacks {exc}", throttle_duration_sec=5.0)
            return
        position = self._logic.on_tracks(self._now(), stamp, width, height, tracks)
        if self._logic.disagree_count != self._last_disagree:
            self._last_disagree = self._logic.disagree_count
            self.get_logger().warning(
                "range sources disagree by more than 3 sigma; using the nearer for safety",
                throttle_duration_sec=5.0,
            )
        if position is None:
            return
        out = PointStamped()
        out.header.frame_id = self._camera_frame
        out.header.stamp = contract.seconds_to_stamp(position.stamp, TimeMsg)
        out.point.x, out.point.y, out.point.z = position.x, position.y, position.z
        self._position_pub.publish(out)

    def _on_lock(self, msg):
        payload = self._decode(msg, "lock")
        if payload is None:
            return
        self._logic.on_lock(self._now(), payload.get("track_id"), payload.get("reason", ""))

    def _on_mode(self, msg):
        self._logic.on_mode(msg.data.strip())

    def _on_scan(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        try:
            tf = self._tf_buffer.lookup_transform(self._camera_frame, msg.header.frame_id, stamp)
        except TransformException as exc:
            if self._lidar_tf_ok is not False:
                self.get_logger().warning(
                    f"lidar unavailable: no TF {self._camera_frame} <- {msg.header.frame_id} ({exc}); "
                    "ranging without it until the TF appears"
                )
            self._lidar_tf_ok = False
            return
        if self._lidar_tf_ok is False:
            self.get_logger().info("lidar TF found; lidar ranging enabled")
        self._lidar_tf_ok = True
        q = tf.transform.rotation
        t = tf.transform.translation
        points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        points = transform_points(points, quaternion_to_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))
        self._logic.add_scan(contract.stamp_to_seconds(msg.header.stamp), points[:, :2])

    def _on_depth(self, msg):
        if msg.encoding == "16UC1":
            dtype, scale = np.uint16, 0.001
        elif msg.encoding == "32FC1":
            dtype, scale = np.float32, 1.0
        else:
            if not self._depth_encoding_warned:
                self.get_logger().warning(f"depth encoding {msg.encoding!r} is not 16UC1 or 32FC1; depth off")
                self._depth_encoding_warned = True
            return
        itemsize = np.dtype(dtype).itemsize
        data = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // itemsize)[:, : msg.width]
        self._logic.add_depth(DepthFrame(contract.stamp_to_seconds(msg.header.stamp), data, scale))

    def _on_camera_info(self, msg):
        if self._camera_info_set or not (msg.k[0] > 0.0 and msg.k[4] > 0.0):
            return  # a zero K is "not calibrated": keep using the FOV parameters
        self._logic.set_camera_info(msg.k, msg.width, msg.height)
        self._camera_info_set = True
        self.get_logger().info(f"using intrinsics from CameraInfo (fx={msg.k[0]:.1f} fy={msg.k[4]:.1f})")

    # ------------------------------------------------------------ output

    def _publish_status(self):
        self._status_pub.publish(String(data=contract.encode(self._logic.status(self._now()))))


def main(args=None):
    # SIGINT (Ctrl-C, launch sends it a second time) and SIGTERM only request a clean shutdown of
    # the main thread; spinning happens on a helper thread so no signal can interrupt rclpy teardown.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    node = TrackerNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, name="tracker-spin", daemon=True)
    spinner.start()
    try:
        stop.wait()
    finally:
        executor.shutdown()
        spinner.join(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
