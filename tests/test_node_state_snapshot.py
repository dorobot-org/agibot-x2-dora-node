"""state.get_snapshot — RPC equivalent of the robot.state stream payload."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

GET_MC_ACTION = "/aimdk_msgs/srv/GetMcAction"
PMU = "/aima/hal/pmu/state"


def test_state_snapshot_shape():
    fake = FakeRclpyClient(
        replies={(GET_MC_ACTION, "default"): {
            "code": 0, "msg": "",
            "payload": {"action_desc": "LOCOMOTION_DEFAULT", "action_status": "running"}}},
        latest_snapshots={PMU: {"battery_pct": 75.0, "voltage": 48.0,
                                "current": -2.0, "temp": 35.0, "charging": True}},
    )
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.state.get_snapshot")
    assert r["ok"] is True
    d = r["data"]
    for field in ("ts", "action", "action_desc", "action_status",
                  "hand_type_left", "hand_type_right", "pmu", "uptime_s"):
        assert field in d, f"missing field {field}"
    assert d["action"] == "LOCOMOTION_DEFAULT"
    assert d["pmu"]["battery_pct"] == 75.0
    assert d["pmu"]["charging"] is True
    assert d["hand_type_left"] == "none"  # default until probed
