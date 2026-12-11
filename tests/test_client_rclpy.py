"""AgibotX2Client wires through the rclpy node when real; FakeRclpyClient
mirrors the same surface for tests. The handful of unit tests here
exercise the *protocol* — construction, the close() contract, and the
custom error types — using only the fake."""

import pytest

from agibot_x2_node.client.rclpy import (
    AgibotX2Client,
    AgibotX2Error,
    AgibotX2ServiceError,
    AgibotX2Response,
)
from agibot_x2_node._offline_rclpy import FakeRclpyClient


def test_response_dataclass_defaults():
    r = AgibotX2Response(code=0, msg="", payload={})
    assert r.trace_id is None


def test_client_uses_injected_transport():
    fake = FakeRclpyClient()
    fake.replies[("/aimdk_msgs/srv/GetMcAction", "default")] = {
        "code": 0, "msg": "", "payload": {"action_desc": "STAND_DEFAULT"},
    }
    c = AgibotX2Client(transport=fake)
    r = c.call_service("/aimdk_msgs/srv/GetMcAction", {})
    assert r.payload["action_desc"] == "STAND_DEFAULT"


def test_call_service_raises_on_nonzero_code():
    fake = FakeRclpyClient()
    fake.replies[("/aimdk_msgs/srv/SetMcAction", "default")] = {
        "code": 2003, "msg": "mode rejected", "payload": {}, "trace_id": "t-1",
    }
    c = AgibotX2Client(transport=fake)
    with pytest.raises(AgibotX2ServiceError) as exc:
        c.call_service("/aimdk_msgs/srv/SetMcAction", {})
    assert exc.value.code == 2003
    assert "rejected" in exc.value.msg
    assert exc.value.trace_id == "t-1"


def test_call_service_wraps_transport_exception():
    fake = FakeRclpyClient()
    fake.raises = RuntimeError("transport down")
    c = AgibotX2Client(transport=fake)
    with pytest.raises(AgibotX2Error) as exc:
        c.call_service("/aimdk_msgs/srv/GetMcAction", {})
    assert "transport down" in str(exc.value)


def test_publish_passes_through():
    fake = FakeRclpyClient()
    c = AgibotX2Client(transport=fake)
    c.publish("/aima/mc/locomotion/velocity",
              {"forward_velocity": 0.1, "lateral_velocity": 0.0, "angular_velocity": 0.0,
               "source": "arp-x2-bridge"})
    assert fake.published[-1]["topic"] == "/aima/mc/locomotion/velocity"
    assert fake.published[-1]["msg"]["source"] == "arp-x2-bridge"


def test_latest_passes_through():
    fake = FakeRclpyClient()
    fake.latest_snapshots["/aima/hal/pmu/state"] = {"battery_pct": 50.0}
    c = AgibotX2Client(transport=fake)
    assert c.latest("/aima/hal/pmu/state") == {"battery_pct": 50.0}


def test_close_propagates():
    fake = FakeRclpyClient()
    c = AgibotX2Client(transport=fake)
    c.close()  # must not raise
