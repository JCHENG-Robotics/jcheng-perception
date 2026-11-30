"""ROS two-context test for the uplink relay.

A source publisher joins the relay's source domain (91 here; the shipped config
uses 0, the perception plane), the relay copies each frame, and a sink
subscriber on the capability domain 42 must receive the identical bytes and
capture stamp.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CompressedImage  # noqa: E402

from jcheng_perception_core.relay import RelayConfig, load_relay_config  # noqa: E402
from jcheng_perception_relay.node import UplinkRelay, main  # noqa: E402

SOURCE_DOMAIN = 91
SINK_DOMAIN = 42
TOPIC = '/perception/uplink/relay_test/image_compressed'


def _qos() -> QoSProfile:
    return QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


@pytest.fixture()
def relay():
    instance = UplinkRelay(RelayConfig(SOURCE_DOMAIN, SINK_DOMAIN, (TOPIC,), 1))
    instance.start()
    try:
        yield instance
    finally:
        instance.stop()


def test_shipped_config_relays_the_two_real_uplinks():
    config = load_relay_config(
        Path(__file__).resolve().parents[1] / 'config' / 'relay.yaml'
    )
    assert config.source_domain_id == 0
    assert config.sink_domain_id == 42
    assert config.topics == (
        '/perception/uplink/d435i_ext/image_compressed',
        '/perception/uplink/aurora_wrist/image_compressed',
    )
    assert config.qos_depth == 1


def test_relay_rejects_a_bad_config_before_joining_any_domain(tmp_path):
    path = tmp_path / 'relay.yaml'
    path.write_text('sink_domain_id: 43\ntopics: [/x]\n', encoding='utf-8')
    assert main(['--config', str(path)]) == 2


def test_relay_copies_the_frame_and_capture_stamp_across_domains(relay):
    source_context = Context()
    sink_context = Context()
    rclpy.init(context=source_context, domain_id=SOURCE_DOMAIN)
    rclpy.init(context=sink_context, domain_id=SINK_DOMAIN)
    source_node = Node('relay_test_source', context=source_context)
    sink_node = Node('relay_test_sink', context=sink_context)
    source_executor = SingleThreadedExecutor(context=source_context)
    sink_executor = SingleThreadedExecutor(context=sink_context)
    source_executor.add_node(source_node)
    sink_executor.add_node(sink_node)
    received = []
    publisher = source_node.create_publisher(CompressedImage, TOPIC, _qos())
    sink_node.create_subscription(CompressedImage, TOPIC, received.append, _qos())
    threads = [
        threading.Thread(target=source_executor.spin, name='test-source', daemon=True),
        threading.Thread(target=sink_executor.spin, name='test-sink', daemon=True),
    ]
    for thread in threads:
        thread.start()
    try:
        message = CompressedImage()
        message.header.stamp.sec = 1234
        message.header.stamp.nanosec = 567890
        message.format = 'jpeg'
        message.data = b'\xff\xd8relay-frame'
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not received:
            publisher.publish(message)
            time.sleep(0.1)
        assert received, 'relay did not deliver a frame to domain 42'
        forwarded = received[0]
        assert forwarded.data == message.data
        assert forwarded.format == 'jpeg'
        assert forwarded.header.stamp.sec == 1234
        assert forwarded.header.stamp.nanosec == 567890
        assert relay.forwarded >= 1
    finally:
        source_executor.shutdown()
        sink_executor.shutdown()
        for thread in threads:
            thread.join(timeout=2.0)
        source_node.destroy_node()
        sink_node.destroy_node()
        if rclpy.ok(context=source_context):
            rclpy.shutdown(context=source_context)
        if rclpy.ok(context=sink_context):
            rclpy.shutdown(context=sink_context)
