"""bms.get_state reads the cached PMU topic snapshot."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

PMU = "/aima/hal/pmu/state"


def test_bms_get_state_from_pmu_snapshot():
    fake = FakeRclpyClient(latest_snapshots={
        PMU: {"battery_pct": 87.5, "voltage": 48.2, "current": -3.1,
              "temp": 36.0, "charging": False},
    })
    node = make_node(fake)
    r = send(node, "vendor.agibot.x2.bms.get_state")
    assert r["ok"] is True
    assert r["data"]["battery_pct"] == 87.5
    assert r["data"]["voltage"] == 48.2
    assert r["data"]["charging"] is False


def test_bms_get_state_no_snapshot_returns_nulls():
    node = make_node()  # no PMU snapshot loaded
    r = send(node, "vendor.agibot.x2.bms.get_state")
    assert r["ok"] is True
    assert r["data"]["battery_pct"] is None
    assert r["data"]["charging"] is False
