from __future__ import annotations

import pytest
import yaml

from jcheng_perception_core.relay import RelayConfig, load_relay_config


def _write(tmp_path, **overrides):
    payload = {
        "source_domain_id": 0,
        "sink_domain_id": 42,
        "topics": [
            "/perception/uplink/d435i_ext/image_compressed",
            "/perception/uplink/aurora_wrist/image_compressed",
        ],
        "qos_depth": 1,
    }
    payload.update(overrides)
    path = tmp_path / "relay.yaml"
    path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    return path


def test_loads_the_perception_to_capability_config(tmp_path):
    config = load_relay_config(_write(tmp_path))
    assert config == RelayConfig(
        source_domain_id=0,
        sink_domain_id=42,
        topics=(
            "/perception/uplink/d435i_ext/image_compressed",
            "/perception/uplink/aurora_wrist/image_compressed",
        ),
        qos_depth=1,
    )


def test_rejects_a_non_capability_sink(tmp_path):
    with pytest.raises(ValueError, match="sink_domain_id"):
        load_relay_config(_write(tmp_path, sink_domain_id=43))


def test_rejects_same_source_and_sink(tmp_path):
    with pytest.raises(ValueError, match="must differ"):
        load_relay_config(_write(tmp_path, source_domain_id=42))


def test_rejects_empty_topics(tmp_path):
    with pytest.raises(ValueError, match="topics"):
        load_relay_config(_write(tmp_path, topics=[]))


def test_rejects_relative_or_duplicate_topics(tmp_path):
    with pytest.raises(ValueError, match="absolute"):
        load_relay_config(_write(tmp_path, topics=["perception/uplink/x"]))
    with pytest.raises(ValueError, match="duplicate"):
        load_relay_config(
            _write(tmp_path, topics=["/a", "/a"])
        )


def test_rejects_bad_qos_depth(tmp_path):
    with pytest.raises(ValueError, match="qos_depth"):
        load_relay_config(_write(tmp_path, qos_depth=0))


def test_rejects_a_non_mapping_and_bad_domain(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text("- not\n- a\n- mapping\n", encoding="utf-8")
    with pytest.raises(ValueError, match="mapping"):
        load_relay_config(path)
    with pytest.raises(ValueError, match="source_domain_id"):
        load_relay_config(_write(tmp_path, source_domain_id="zero"))
