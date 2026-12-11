"""Lifecycle: start() (guard + hand probe + input source + advert + workers)
and stop() (safe hold + input-source release)."""

import json

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.client.types import HandType
from agibot_x2_node.controller_guard import ControllerGuardError
from agibot_x2_node.node import AgibotX2Node
from tests._nodeharness import ROBOT_ID, make_node

GET_HAND_TYPE = "/aimdk_msgs/srv/GetHandType"
SET_INPUT_SOURCE = "/aimdk_msgs/srv/SetMcInputSource"
SET_MC_ACTION = "/aimdk_msgs/srv/SetMcAction"


class _F:
    def __init__(self):
        self.sent = []

    def send_output(self, output_id, payload, meta=None):
        self.sent.append((output_id, payload.to_pylist()))


def test_start_publishes_capabilities_once():
    node = make_node()
    f = _F()
    node.start(f)
    node.start(f)  # idempotent
    adverts = [p for port, p in f.sent if port == "capabilities"]
    assert len(adverts) == 1
    node.stop()


def test_start_probes_hand_type():
    fake = FakeRclpyClient(replies={
        (GET_HAND_TYPE, "default"): {
            "code": 0, "msg": "",
            "payload": {"left_hands_type": 1, "right_hands_type": 2}},
    })
    node = make_node(fake)
    node.start(_F())
    assert node._hand_type_left == HandType.DEXTEROUS
    assert node._hand_type_right == HandType.GRIPPER
    node.stop()


def test_start_registers_input_source():
    fake = FakeRclpyClient()
    node = make_node(fake)
    node.start(_F())
    calls = [c for c in fake.service_calls if c["service"] == SET_INPUT_SOURCE]
    add_calls = [c for c in calls if c["request"]["action"] == "ADD"]
    assert len(add_calls) == 1
    src = add_calls[0]["request"]["input_source"]
    assert src["name"] == "arp-x2-bridge"
    assert src["priority"] == 50
    node.stop()


def test_start_refuses_when_graph_unreachable():
    fake = FakeRclpyClient()
    fake.health_check = lambda: False  # type: ignore[assignment]
    node = make_node(fake)
    try:
        node.start(_F())
        assert False, "start() should have raised ControllerGuardError"
    except ControllerGuardError:
        pass


def test_stop_releases_input_source_and_damps():
    fake = FakeRclpyClient()
    node = make_node(fake)
    node.start(_F())
    fake.service_calls.clear()
    node.stop()
    delete_calls = [c for c in fake.service_calls
                    if c["service"] == SET_INPUT_SOURCE and c["request"]["action"] == "DELETE"]
    assert len(delete_calls) == 1
    damp = [c for c in fake.service_calls if c["service"] == SET_MC_ACTION]
    assert any(c["request"]["action_desc"] == "DAMPING_DEFAULT" for c in damp)


def test_deadman_engages_damping_and_clears_slot():
    fake = FakeRclpyClient()
    node = make_node(fake, HEARTBEAT_TIMEOUT_MS="1")
    node._slot_holder = "ctrl"
    assert node._watchdog is not None
    node._watchdog.set_motion_active(True)
    # Force a timeout, then fire a tick.
    import time
    time.sleep(0.01)
    f = _F()
    fired = node.tick_watchdog_once(f)
    assert fired is True
    assert node._slot_holder is None
    damp = [c for c in fake.service_calls
            if c["service"] == SET_MC_ACTION and c["request"]["action_desc"] == "DAMPING_DEFAULT"]
    assert len(damp) >= 1
    # deadman_timeout safety event published.
    events = [json.loads(p[0]) for port, p in f.sent if port == "safety_event"]
    assert any(e["payload"]["event"] == "deadman_timeout" for e in events)
