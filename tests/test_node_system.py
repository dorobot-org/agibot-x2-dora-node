"""system.get_state + diagnostics.ping."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

GET_MC_ACTION = "/aimdk_msgs/srv/GetMcAction"
PMU = "/aima/hal/pmu/state"


def test_system_get_state_reports_mode_and_pmu():
    fake = FakeRclpyClient(
        replies={(GET_MC_ACTION, "default"): {
            "code": 0, "msg": "",
            "payload": {"action_desc": "STAND_DEFAULT", "action_status": "running"}}},
        latest_snapshots={PMU: {"battery_pct": 90.0, "voltage": 49.0}},
    )
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.system.get_state")
    assert r["ok"] is True
    assert r["data"]["mode"] == "STAND_DEFAULT"
    assert r["data"]["pmu"]["battery_pct"] == 90.0
    assert r["data"]["sdk_version"] == "0.9.0"
    assert isinstance(r["data"]["uptime_s"], int)


def test_diagnostics_ping_echoes_and_reports_version():
    node = make_node()
    r = send(node, "vendor.agibot.x2.diagnostics.ping", params={"echo": "pong"})
    assert r["ok"] is True
    assert r["data"]["echo"] == "pong"
    assert r["data"]["node_version"]
    assert r["data"]["spec_major"] == 1
    assert r["data"]["sdk_version"] == "0.9.0"
