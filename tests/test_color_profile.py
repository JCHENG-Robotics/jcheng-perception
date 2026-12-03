"""Colour-profile fallback: MJPG first, RGB then YUYV when it is not streamed.

The 2026-12-03 Orin tree delivers no MJPG frames on either Gemini camera; a
pipeline that asks for MJPG starts and then never produces a frame. The
producer must therefore fall back instead of hanging on an empty stream.
"""

import sys

import pytest

from helpers import REPO_ROOT

SCRIPTS = REPO_ROOT / 'scripts'
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import live_fused_target  # noqa: E402


class FakeFormat:
    MJPG = 'MJPG'
    RGB = 'RGB'
    YUYV = 'YUYV'


class FakeOB:
    OBFormat = FakeFormat
    OBSensorType = type('T', (), {'COLOR_SENSOR': 'colour'})


class FakeProfiles:
    def __init__(self, supported, default='default'):
        self.supported = supported
        self.default = default
        self.asked = []

    def get_video_stream_profile(self, width, height, fmt, fps):
        self.asked.append(fmt)
        if fmt not in self.supported:
            raise RuntimeError('unsupported {}'.format(fmt))
        return (fmt, width, height, fps)

    def get_default_video_stream_profile(self):
        return self.default


class FakePipeline:
    def __init__(self, profiles):
        self.profiles = profiles

    def get_stream_profile_list(self, kind):
        assert kind == 'colour'
        return self.profiles


def test_prefers_mjpg_when_supported():
    profiles = FakeProfiles({'MJPG', 'RGB'})
    choice = live_fused_target._color_profile(FakeOB, FakePipeline(profiles))
    assert choice == ('MJPG', 640, 480, 30)
    assert profiles.asked == ['MJPG']


def test_falls_back_to_rgb_when_mjpg_is_missing():
    profiles = FakeProfiles({'RGB', 'YUYV'})
    choice = live_fused_target._color_profile(FakeOB, FakePipeline(profiles))
    assert choice == ('RGB', 640, 480, 30)
    assert profiles.asked == ['MJPG', 'RGB']


def test_falls_back_to_yuyv_and_finally_the_default():
    profiles = FakeProfiles({'YUYV'})
    choice = live_fused_target._color_profile(FakeOB, FakePipeline(profiles))
    assert choice == ('YUYV', 640, 480, 30)

    empty = FakeProfiles(set(), default='fallback')
    assert live_fused_target._color_profile(
        FakeOB, FakePipeline(empty)) == 'fallback'


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__]))
