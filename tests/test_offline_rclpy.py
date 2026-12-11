"""FakeRclpyClient is the offline contract for AgibotX2Client.

It records publishes, answers service calls from a configurable reply
table, and exposes latest() against a configurable topic snapshot table.
"""
import pytest

from agibot_x2_node._offline_rclpy import FakeRclpyClient


def test_call_service_returns_zero_code_by_default():
    c = FakeRclpyClient()
    resp = c.call_service("/aimdk_msgs/srv/GetMcAction", {})
    assert resp.code == 0
    assert resp.msg == ""
    assert resp.payload == {}
    assert resp.trace_id is None or isinstance(resp.trace_id, str)


def test_call_service_returns_configured_reply():
    c = FakeRclpyClient()
    c.replies[("/aimdk_msgs/srv/GetMcAction", "default")] = {
        "code": 0,
        "msg": "",
        "payload": {"action_desc": "LOCOMOTION_DEFAULT", "action_status": "running"},
    }
    resp = c.call_service("/aimdk_msgs/srv/GetMcAction", {})
    assert resp.payload["action_desc"] == "LOCOMOTION_DEFAULT"


def test_call_service_records_request():
    c = FakeRclpyClient()
    c.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "STAND_DEFAULT"})
    assert c.service_calls[-1] == {
        "service": "/aimdk_msgs/srv/SetMcAction",
        "request": {"action_desc": "STAND_DEFAULT"},
    }


def test_publish_records_message():
    c = FakeRclpyClient()
    c.publish("/aima/mc/locomotion/velocity",
              {"forward_velocity": 0.2, "lateral_velocity": 0.0, "angular_velocity": 0.0})
    assert c.published[-1]["topic"] == "/aima/mc/locomotion/velocity"
    assert c.published[-1]["msg"]["forward_velocity"] == 0.2


def test_latest_returns_configured_snapshot():
    c = FakeRclpyClient()
    c.latest_snapshots["/aima/hal/pmu/state"] = {
        "battery_pct": 87.0, "voltage": 48.1,
    }
    snap = c.latest("/aima/hal/pmu/state")
    assert snap["battery_pct"] == 87.0


def test_latest_returns_none_when_no_snapshot():
    c = FakeRclpyClient()
    assert c.latest("/aima/hal/pmu/state") is None


def test_health_check_default_true():
    assert FakeRclpyClient().health_check() is True


def test_raises_passthrough_for_service():
    c = FakeRclpyClient()
    c.raises = RuntimeError("simulated transport failure")
    with pytest.raises(RuntimeError, match="simulated"):
        c.call_service("/x", {})


def test_raises_is_one_shot():
    c = FakeRclpyClient()
    c.raises = RuntimeError("once")
    with pytest.raises(RuntimeError, match="once"):
        c.call_service("/x", {})
    # Next call must succeed normally
    resp = c.call_service("/y", {})
    assert resp.code == 0
