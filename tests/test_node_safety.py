"""Safety verbs (X2 1.0 — derived emergency, no fault module yet)."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

GET_MC_ACTION = "/aimdk_msgs/srv/GetMcAction"


def _node_with_action(action_desc):
    fake = FakeRclpyClient(replies={
        (GET_MC_ACTION, "default"): {
            "code": 0, "msg": "",
            "payload": {"action_desc": action_desc, "action_status": "running"},
        }
    })
    return make_node(fake)


def test_get_emergency_true_when_passive():
    node = _node_with_action("PASSIVE_DEFAULT")
    r = send(node, "vendor.agibot.x2.safety.get_emergency")
    assert r["ok"] is True
    assert r["data"]["emergency"] is True
    assert r["data"]["action"] == "PASSIVE_DEFAULT"


def test_get_emergency_true_when_damping():
    node = _node_with_action("DAMPING_DEFAULT")
    r = send(node, "vendor.agibot.x2.safety.get_emergency")
    assert r["data"]["emergency"] is True


def test_get_emergency_false_when_locomotion():
    node = _node_with_action("LOCOMOTION_DEFAULT")
    r = send(node, "vendor.agibot.x2.safety.get_emergency")
    assert r["data"]["emergency"] is False
    assert r["data"]["action"] == "LOCOMOTION_DEFAULT"


def test_get_alerts_empty_list():
    node = make_node()
    r = send(node, "vendor.agibot.x2.safety.get_alerts")
    assert r["ok"] is True
    assert r["data"]["alerts"] == []


def test_clear_alert_not_applied():
    node = make_node()
    r = send(node, "vendor.agibot.x2.safety.clear_alert", params={"alert_id": "x"})
    assert r["ok"] is True
    assert r["data"]["applied"] is False
    assert "reason" in r["data"]
