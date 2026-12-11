"""X2StateCache assembles X2State from a GetMcAction service call plus
the latest PMU snapshot. Tests inject FakeRclpyClient."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.client.state import X2StateCache
from agibot_x2_node.client.types import HandType, X2Mode


def test_poll_once_returns_default_when_no_data():
    client = AgibotX2Client(transport=FakeRclpyClient())
    cache = X2StateCache(client=client, hand_left=HandType.NONE, hand_right=HandType.NONE)
    state = cache.poll_once()
    assert state.action == X2Mode.PASSIVE_DEFAULT


def test_poll_once_uses_get_mc_action_payload():
    fake = FakeRclpyClient()
    fake.replies[("/aimdk_msgs/srv/GetMcAction", "default")] = {
        "code": 0, "msg": "", "payload": {
            "action_desc": "LOCOMOTION_DEFAULT",
            "action_status": "running",
        },
    }
    client = AgibotX2Client(transport=fake)
    cache = X2StateCache(client=client, hand_left=HandType.DEXTEROUS,
                         hand_right=HandType.GRIPPER)
    state = cache.poll_once()
    assert state.action == X2Mode.LOCOMOTION_DEFAULT
    assert state.action_status == "running"
    assert state.hand_type_left == HandType.DEXTEROUS
    assert state.hand_type_right == HandType.GRIPPER


def test_poll_once_pulls_pmu_from_latest():
    fake = FakeRclpyClient()
    fake.latest_snapshots["/aima/hal/pmu/state"] = {
        "battery_pct": 81.3, "voltage": 48.2, "current": 5.1, "temp": 35.0,
        "charging": False,
    }
    client = AgibotX2Client(transport=fake)
    cache = X2StateCache(client=client)
    state = cache.poll_once()
    assert state.battery_pct == 81.3
    assert state.voltage == 48.2


def test_poll_once_survives_service_failure():
    fake = FakeRclpyClient()
    fake.replies[("/aimdk_msgs/srv/GetMcAction", "default")] = {
        "code": 5001, "msg": "service down", "payload": {},
    }
    client = AgibotX2Client(transport=fake)
    cache = X2StateCache(client=client)
    state = cache.poll_once()
    # Returns the last-known (default) state instead of raising.
    assert state.action == X2Mode.PASSIVE_DEFAULT
    assert cache.consecutive_failures == 1
