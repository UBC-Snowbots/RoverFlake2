"""Publish one Follow! command on /astronaut/command.

    ros2 run orion_follow send_command FOLLOW
    ros2 run orion_follow send_command FOLLOW --track-id 3 --source button
    ros2 run orion_follow send_command CANCEL

The command goes out as the JSON string from the contract. The tool first waits for a subscriber
so the message is not lost to discovery, then waits for the delivery acknowledgement. Exit code 0
means delivered, 1 means no subscriber appeared in time or delivery was not acknowledged.
"""

import argparse
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from orion_follow import contract

# Same QoS as the mission node's command subscriptions.
EVENT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10
)


def build_parser():
    parser = argparse.ArgumentParser(
        prog="send_command", description="Publish one Follow! command on /astronaut/command."
    )
    parser.add_argument(
        "command",
        type=str.upper,
        choices=contract.COMMANDS,
        help="command to send (case insensitive)",
    )
    parser.add_argument(
        "--track-id",
        type=int,
        default=None,
        help="Orion track id the command refers to; only FOLLOW uses it (default: none)",
    )
    parser.add_argument(
        "--source",
        choices=contract.COMMAND_SOURCES,
        default="cli",
        help="where the command comes from (default: cli)",
    )
    parser.add_argument(
        "--topic", default=contract.ASTRONAUT_COMMAND_TOPIC, help="topic to publish on"
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="seconds to wait for a subscriber and for delivery (default: 5)",
    )
    return parser


def main(argv=None):
    args = build_parser().parse_args(remove_ros_args(args=argv if argv is not None else sys.argv)[1:])
    rclpy.init(args=argv)
    node = rclpy.create_node("send_command")
    try:
        publisher = node.create_publisher(String, args.topic, EVENT_QOS)
        deadline = time.monotonic() + args.timeout
        while publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                print(
                    f"send_command: no subscriber on {args.topic} after {args.timeout:g} s; "
                    "is mission_node running? Nothing was sent.",
                    file=sys.stderr,
                )
                return 1
            rclpy.spin_once(node, timeout_sec=0.05)

        payload = {
            "stamp": node.get_clock().now().nanoseconds * 1e-9,
            "command": args.command,
            "source": args.source,
            "track_id": args.track_id,
        }
        publisher.publish(String(data=contract.encode(payload)))
        remaining = max(deadline - time.monotonic(), 0.5)
        if not publisher.wait_for_all_acked(Duration(seconds=remaining)):
            print(
                f"send_command: {args.command} was published but not acknowledged "
                f"within {remaining:.1f} s",
                file=sys.stderr,
            )
            return 1
        track = "" if args.track_id is None else f" track {args.track_id}"
        print(f"sent {args.command} ({args.source}{track}) on {args.topic}")
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
