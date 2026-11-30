"""ROS-free configuration for the perception uplink relay.

The relay is the one bridge that copies the Pi edge's compressed uplink from
the perception domain (0) to the capability domain (42) for a capability
consumer. It does not decode, re-encode or re-stamp frames; the only allowed
change is the domain.

Keeping the parser here makes it testable without rclpy: the ROS node in
``jcheng_perception_relay`` is a thin two-context wrapper around this config.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

MAX_DOMAIN_ID = 232
CAPABILITY_DOMAIN_ID = 42


@dataclass(frozen=True)
class RelayConfig:
    source_domain_id: int
    sink_domain_id: int
    topics: tuple[str, ...]
    qos_depth: int = 1


def _domain(value: object, field: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{field} must be an integer")
    if not 0 <= value <= MAX_DOMAIN_ID:
        raise ValueError(f"{field} must be 0..{MAX_DOMAIN_ID}")
    return int(value)


def load_relay_config(path: str | Path) -> RelayConfig:
    """Load and validate a relay config; raise ``ValueError`` on violation."""
    payload = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("relay config must be a mapping")
    source = _domain(payload.get("source_domain_id", 0), "source_domain_id")
    sink = _domain(payload.get("sink_domain_id", CAPABILITY_DOMAIN_ID), "sink_domain_id")
    if sink != CAPABILITY_DOMAIN_ID:
        raise ValueError(
            f"sink_domain_id must be {CAPABILITY_DOMAIN_ID} (the capability plane)"
        )
    if source == sink:
        raise ValueError("source and sink domains must differ")

    raw_topics = payload.get("topics")
    if not isinstance(raw_topics, list) or not raw_topics:
        raise ValueError("topics must be a non-empty list")
    topics: list[str] = []
    for item in raw_topics:
        if not isinstance(item, str) or not item.startswith("/"):
            raise ValueError(f"topic {item!r} must be an absolute topic name")
        if item in topics:
            raise ValueError(f"duplicate topic {item!r}")
        topics.append(item)

    depth = payload.get("qos_depth", 1)
    if isinstance(depth, bool) or not isinstance(depth, int) or not 1 <= depth <= 100:
        raise ValueError("qos_depth must be an integer 1..100")
    return RelayConfig(
        source_domain_id=source,
        sink_domain_id=sink,
        topics=tuple(topics),
        qos_depth=int(depth),
    )


__all__ = ["CAPABILITY_DOMAIN_ID", "MAX_DOMAIN_ID", "RelayConfig", "load_relay_config"]
