"""Two-context uplink relay: perception domain -> capability domain 42.

The frames are republished unchanged (JPEG bytes and header stamp). The relay
is not a decoder, encoder or TF source; it only crosses the domain boundary so
a capability module on 42 can observe the same compressed streams.
"""

from __future__ import annotations

import argparse
import sys
import threading
from pathlib import Path

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage

from jcheng_perception_core.relay import RelayConfig, load_relay_config


class UplinkRelay:
    """Copy compressed frames from the source domain to the capability domain."""

    def __init__(self, config: RelayConfig) -> None:
        self._config = config
        self._source_context = Context()
        self._sink_context = Context()
        rclpy.init(context=self._source_context, domain_id=config.source_domain_id)
        rclpy.init(context=self._sink_context, domain_id=config.sink_domain_id)
        self._source_node = Node(
            'jcheng_perception_relay_source', context=self._source_context
        )
        self._sink_node = Node(
            'jcheng_perception_relay_sink', context=self._sink_context
        )
        qos = QoSProfile(
            depth=config.qos_depth,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publishers = {}
        for topic in config.topics:
            self._publishers[topic] = self._sink_node.create_publisher(
                CompressedImage, topic, qos
            )
            self._source_node.create_subscription(
                CompressedImage, topic, self._forward(topic), qos
            )
        self._source_executor = SingleThreadedExecutor(context=self._source_context)
        self._sink_executor = SingleThreadedExecutor(context=self._sink_context)
        self._source_executor.add_node(self._source_node)
        self._sink_executor.add_node(self._sink_node)
        self._threads = [
            threading.Thread(
                target=self._source_executor.spin, name='relay-source', daemon=True
            ),
            threading.Thread(
                target=self._sink_executor.spin, name='relay-sink', daemon=True
            ),
        ]
        self._started = False
        self._stopped = False
        self._forwarded = 0
        self._source_node.get_logger().info(
            'uplink relay ready: domain {} -> {} topics {}'.format(
                config.source_domain_id,
                config.sink_domain_id,
                ', '.join(config.topics),
            )
        )

    def _forward(self, topic: str):
        def _callback(message: CompressedImage) -> None:
            self._publishers[topic].publish(message)
            self._forwarded += 1

        return _callback

    @property
    def forwarded(self) -> int:
        return self._forwarded

    def start(self) -> None:
        if self._started or self._stopped:
            return
        for thread in self._threads:
            thread.start()
        self._started = True

    def wait(self) -> None:
        for thread in self._threads:
            thread.join()

    def stop(self) -> None:
        if self._stopped:
            return
        self._stopped = True
        self._source_executor.shutdown()
        self._sink_executor.shutdown()
        for thread in self._threads:
            thread.join(timeout=2.0)
        self._source_node.destroy_node()
        self._sink_node.destroy_node()
        if rclpy.ok(context=self._source_context):
            rclpy.shutdown(context=self._source_context)
        if rclpy.ok(context=self._sink_context):
            rclpy.shutdown(context=self._sink_context)


def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='relay YAML config')
    args, _unknown = parser.parse_known_args(argv)
    return args


def main(argv: list[str] | None = None) -> int:
    args = _parse(argv)
    try:
        config = load_relay_config(Path(args.config))
    except (OSError, ValueError) as exc:
        print(f'uplink relay config error: {exc}', file=sys.stderr)
        return 2
    relay = UplinkRelay(config)
    relay.start()
    try:
        relay.wait()
    except KeyboardInterrupt:
        pass
    finally:
        relay.stop()
    return 0


__all__ = ['UplinkRelay', 'main']
