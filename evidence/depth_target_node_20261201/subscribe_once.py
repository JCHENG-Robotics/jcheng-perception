#!/usr/bin/env python3
"""Wait for one /perception/cell_target message and print its JSON.

Best-effort QoS to match the node. Run with the ROS 2 environment sourced and
ROS_DOMAIN_ID=42; it blocks until the first message (up to ``--timeout``).
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String


class Once(Node):
    def __init__(self, topic):
        super().__init__('cell_target_once')
        self.data = None
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(String, topic, self._on_message, qos)

    def _on_message(self, message):
        self.data = message.data


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/perception/cell_target')
    parser.add_argument('--timeout', type=float, default=15.0)
    args = parser.parse_args()
    rclpy.init()
    node = Once(args.topic)
    started = node.get_clock().now()
    try:
        while node.data is None:
            rclpy.spin_once(node, timeout_sec=0.5)
            elapsed = (node.get_clock().now() - started).nanoseconds / 1e9
            if elapsed > args.timeout:
                raise SystemExit('no message within {:.1f} s'.format(
                    args.timeout))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(node.data)


if __name__ == '__main__':
    main()
