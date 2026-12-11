"""light.set / light.get against the LED strip service."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

SET_LED = "/aimdk_msgs/srv/SetLedStrip"
GET_LED = "/aimdk_msgs/srv/GetLedStrip"


def test_light_set_calls_set_led_strip():
    fake = FakeRclpyClient()
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.light.set",
             params={"mode": 1, "r": 255, "g": 0, "b": 0})
    assert r["ok"] is True
    assert r["data"]["applied"] is True
    calls = [c for c in fake.service_calls if c["service"] == SET_LED]
    assert len(calls) == 1
    assert calls[0]["request"]["r"] == 255


def test_light_get_returns_payload():
    fake = FakeRclpyClient(replies={
        (GET_LED, "default"): {"code": 0, "msg": "",
                               "payload": {"mode": 2, "r": 0, "g": 255, "b": 0}},
    })
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.light.get")
    assert r["ok"] is True
    assert r["data"]["mode"] == 2
    assert r["data"]["g"] == 255
