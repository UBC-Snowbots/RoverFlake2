"""ROS 2 wrapper around the mission state machine.

Subscribes to /orion/command, /astronaut/command, /astronaut/follow_status and /astronaut/position.
Publishes /astronaut/mode (latched), /astronaut/lock, /astronaut/come_goal and /arm/handoff_request.
All behaviour lives in ``orion_follow.mission``; this node only converts messages and logs.
"""

import signal
import threading

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from orion_follow import contract
from orion_follow.mission import (
    Command,
    MissionConfig,
    MissionMachine,
    Pose,
    Status,
)

# Position and status are streams: best effort subscriptions connect to both reliable and best effort
# publishers and never block on a slow reader.
STREAM_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5
)
# The mode is a state, so a late subscriber must get the current value.
LATCHED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
# Commands, lock requests, the come goal and handoff requests are edge events: reliable, not latched,
# so a node that starts later never replays an old COME or FETCH.
EVENT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10
)


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        defaults = MissionConfig()
        topics = {
            "orion_command_topic": contract.ORION_COMMAND_TOPIC,
            "astronaut_command_topic": contract.ASTRONAUT_COMMAND_TOPIC,
            "mode_topic": contract.MODE_TOPIC,
            "lock_topic": contract.LOCK_TOPIC,
            "position_topic": contract.POSITION_TOPIC,
            "status_topic": contract.STATUS_TOPIC,
            "come_goal_topic": contract.COME_GOAL_TOPIC,
            "handoff_topic": contract.HANDOFF_TOPIC,
        }
        for name, default in topics.items():
            self.declare_parameter(name, default)
        for name in (
            "debounce_s",
            "pose_fresh_s",
            "status_stale_s",
            "lost_hold_s",
            "come_arrive_m",
            "come_timeout_s",
        ):
            self.declare_parameter(name, float(getattr(defaults, name)))
        self.declare_parameter("tick_hz", 10.0)

        def topic(name):
            return self.get_parameter(name).value

        config = MissionConfig(
            **{
                name: float(self.get_parameter(name).value)
                for name in (
                    "debounce_s",
                    "pose_fresh_s",
                    "status_stale_s",
                    "lost_hold_s",
                    "come_arrive_m",
                    "come_timeout_s",
                )
            }
        )
        self._machine = MissionMachine(config)

        self._mode_pub = self.create_publisher(String, topic("mode_topic"), LATCHED_QOS)
        self._lock_pub = self.create_publisher(String, topic("lock_topic"), EVENT_QOS)
        self._come_pub = self.create_publisher(PoseStamped, topic("come_goal_topic"), EVENT_QOS)
        self._handoff_pub = self.create_publisher(String, topic("handoff_topic"), EVENT_QOS)

        for name in ("orion_command_topic", "astronaut_command_topic"):
            self.create_subscription(
                String,
                topic(name),
                lambda msg, origin=topic(name): self._on_command(msg, origin),
                EVENT_QOS,
            )
        self.create_subscription(String, topic("status_topic"), self._on_status, STREAM_QOS)
        self.create_subscription(PointStamped, topic("position_topic"), self._on_position, STREAM_QOS)

        self._published_mode = None
        self._publish_mode(self._machine.mode)
        self.create_timer(1.0 / float(self.get_parameter("tick_hz").value), self._on_tick)
        self.get_logger().info(
            f"mission_node ready, mode {self._machine.mode}; commands on "
            f"{topic('orion_command_topic')} and {topic('astronaut_command_topic')}"
        )

    # ------------------------------------------------------------------ inputs

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_command(self, msg: String, origin: str) -> None:
        try:
            cmd = Command.from_payload(contract.decode(msg.data))
        except (ValueError, TypeError, AttributeError) as error:
            self.get_logger().warning(f"dropped bad command on {origin}: {error}: {msg.data[:120]!r}")
            return
        self._apply(self._machine.on_command(cmd, self._now()), origin)

    def _on_status(self, msg: String) -> None:
        try:
            status = Status.from_payload(contract.decode(msg.data))
        except (ValueError, TypeError, AttributeError) as error:
            self.get_logger().warning(f"dropped bad status: {error}", throttle_duration_sec=5.0)
            return
        self._apply(self._machine.on_status(status, self._now()), "status")

    def _on_position(self, msg: PointStamped) -> None:
        pose = Pose(
            x=msg.point.x,
            y=msg.point.y,
            z=msg.point.z,
            stamp=contract.stamp_to_seconds(msg.header.stamp),
            frame_id=msg.header.frame_id or contract.CAMERA_FRAME,
        )
        self._apply(self._machine.on_pose(pose, self._now()), "position")

    def _on_tick(self) -> None:
        self._apply(self._machine.tick(self._now()), "timer")

    # ----------------------------------------------------------------- outputs

    def _apply(self, actions, origin: str) -> None:
        for line in actions.events:
            self.get_logger().info(f"[{origin}] {line}")
        # Supporting messages go out before the mode so a reader that acts on the mode change
        # already has the lock request, come goal or handoff request.
        for lock in actions.locks:
            self._lock_pub.publish(
                String(
                    data=contract.encode(
                        {"stamp": self._now(), "track_id": lock.track_id, "reason": lock.reason}
                    )
                )
            )
        if actions.come_goal is not None:
            self._come_pub.publish(self._to_pose_stamped(actions.come_goal))
        if actions.handoff is not None:
            pose = actions.handoff.astronaut_pose
            self._handoff_pub.publish(
                String(
                    data=contract.encode(
                        {
                            "stamp": self._now(),
                            "action": actions.handoff.action,
                            "astronaut_pose": None
                            if pose is None
                            else {
                                "x": pose.x,
                                "y": pose.y,
                                "z": pose.z,
                                "frame_id": pose.frame_id,
                                "stamp": pose.stamp,
                            },
                        }
                    )
                )
            )
        if actions.mode is not None:
            self._publish_mode(actions.mode)

    def _publish_mode(self, mode: str) -> None:
        if mode == self._published_mode:
            return
        self._published_mode = mode
        self._mode_pub.publish(String(data=mode))

    @staticmethod
    def _to_pose_stamped(pose: Pose) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = pose.frame_id
        msg.header.stamp = contract.seconds_to_stamp(pose.stamp, type(msg.header.stamp))
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        msg.pose.position.z = pose.z
        msg.pose.orientation.w = 1.0
        return msg


def main(args=None):
    # Ctrl-C reaches the node twice under ros2 launch (terminal group and launch itself). The Python
    # handler only sets an event, so a second signal during cleanup is harmless.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    node = MissionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, name="mission-spin", daemon=True)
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
