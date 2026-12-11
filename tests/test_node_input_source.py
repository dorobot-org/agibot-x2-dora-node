"""Input-source lifecycle: ADD on start, DELETE on stop, and the
INPUT_SOURCE_NOT_REGISTERED guard on planning_move."""

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from tests._nodeharness import make_node, send

SET_INPUT_SOURCE = "/aimdk_msgs/srv/SetMcInputSource"


class _F:
    @staticmethod
    def send_output(output_id, payload, meta=None):
        pass


def test_start_then_stop_calls_add_then_delete():
    fake = FakeRclpyClient()
    node = make_node(fake)
    node.start(_F)
    node.stop()
    calls = [c for c in fake.service_calls if c["service"] == SET_INPUT_SOURCE]
    assert calls[0]["request"]["action"] == "ADD"
    assert any(c["request"]["action"] == "DELETE" for c in calls)


def test_start_continues_when_input_source_add_fails():
    fake = FakeRclpyClient(replies={
        (SET_INPUT_SOURCE, "default"): {"code": 9001,
                                        "msg": "name already registered", "payload": {}},
    })
    node = make_node(fake)
    node.start(_F)
    assert node._started is True
    assert node._input_source_registered is False
    node.stop()


def test_planning_move_rejected_when_not_registered():
    fake = FakeRclpyClient(replies={
        (SET_INPUT_SOURCE, "default"): {"code": 9001,
                                        "msg": "name already registered", "payload": {}},
    })
    node = make_node(fake)
    node.start(_F)
    r = send(node, "vendor.agibot.x2.motion.planning_move",
             params={"forward_velocity": 0.2})
    assert r["ok"] is False
    assert r["code"] == "INPUT_SOURCE_NOT_REGISTERED"
    node.stop()
