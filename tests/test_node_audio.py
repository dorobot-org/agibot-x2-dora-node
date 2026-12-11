"""audio.tts / audio.stop."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

PLAY_TTS = "/aimdk_msgs/srv/PlayTts"
STOP_AUDIO = "/aimdk_msgs/srv/StopAudio"


def test_audio_tts_calls_play_tts():
    fake = FakeRclpyClient()
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.audio.tts",
             params={"text": "hello", "volume": 0.8})
    assert r["ok"] is True
    calls = [c for c in fake.service_calls if c["service"] == PLAY_TTS]
    assert len(calls) == 1
    assert calls[0]["request"]["text"] == "hello"
    assert calls[0]["request"]["volume"] == 0.8


def test_audio_tts_missing_text_invalid_params():
    node = make_node()
    r = send(node, "vendor.agibot.x2.audio.tts", params={})
    assert r["ok"] is False
    assert r["code"] == "INVALID_PARAMS"


def test_audio_stop_calls_stop_audio():
    fake = FakeRclpyClient()
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.audio.stop")
    assert r["ok"] is True
    calls = [c for c in fake.service_calls if c["service"] == STOP_AUDIO]
    assert len(calls) == 1
