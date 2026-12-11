"""Tests for AgibotX2Node Motion verbs (rclpy / aimdk_msgs).

vendor.agibot.x2.motion.set_action    →  SetMcAction  {source, action_desc}
vendor.agibot.x2.motion.get_action    →  GetMcAction  {}
vendor.agibot.x2.motion.planning_move →  publish /aima/mc/locomotion/velocity
vendor.agibot.x2.motion.set_neck      →  NOT_IMPLEMENTED_IN_1_0
vendor.agibot.x2.motion.get_neck      →  NOT_IMPLEMENTED_IN_1_0
vendor.agibot.x2.motion.set_hand      →  publish /aima/hal/joint/hand/command (hand-type aware)
vendor.agibot.x2.motion.get_hand      →  /aima/hal/joint/hand/state latest()

Also covers slot claiming, _ControllerBusyError, and watchdog arming.
"""

from __future__ import annotations

import json
import os

import pyarrow as pa

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.node import AgibotX2Node

SET_MC_ACTION = "/aimdk_msgs/srv/SetMcAction"
GET_MC_ACTION = "/aimdk_msgs/srv/GetMcAction"


# ---- test helpers ----


class _FakeDoraNode:
    def __init__(self) -> None:
        self.sent: list[tuple[str, list]] = []

    def send_output(self, port: str, payload, metadata=None):
        self.sent.append((port, payload.to_pylist()))


def _make_node(fake: FakeRclpyClient | None = None, **env_overrides) -> AgibotX2Node:
    env = {"ROBOT_ID": "agibot-x2-test", "HEARTBEAT_TIMEOUT_MS": "1000"}
    env.update(env_overrides)
    for k, v in env.items():
        os.environ[k] = v
    transport = fake if fake is not None else FakeRclpyClient()
    node = AgibotX2Node(client=AgibotX2Client(transport=transport))
    # Motion verbs assume an operational (started) node with a live MC input
    # source; simulate that so handler-level tests don't each call start().
    node._input_source_registered = True
    return node


def _req(verb: str, *, params: dict | None = None, request_id: str = "req-1",
         cmd_token: str | None = None) -> dict:
    auth: dict = {}
    if cmd_token is not None:
        auth["cmd_token"] = cmd_token
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": "agibot-x2-test",
        "request_id": request_id,
        "ts": "2026-05-21T00:00:00Z",
        "auth": auth,
        "params": params or {},
    }


def _event(envelope: dict) -> dict:
    return {"type": "INPUT", "id": "cmd_request",
            "value": pa.array([json.dumps(envelope)])}


def _resp(fake: _FakeDoraNode) -> dict:
    for port, decoded in reversed(fake.sent):
        if port == "cmd_response":
            return json.loads(decoded[0])
    raise AssertionError("no cmd_response published")


def _calls(fake: FakeRclpyClient, service: str) -> list[dict]:
    return [c for c in fake.service_calls if c["service"] == service]


# ---- motion.set_action ----


def test_motion_set_action_ok():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action",
                              params={"action": "STAND_DEFAULT"})), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert r["data"]["applied"] is True
    assert r["data"]["action"] == "STAND_DEFAULT"


def test_motion_set_action_invokes_set_mc_action():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action",
                              params={"action": "LOCOMOTION_DEFAULT"})), fake)
    calls = _calls(transport, SET_MC_ACTION)
    assert len(calls) == 1
    assert calls[0]["request"]["action_desc"] == "LOCOMOTION_DEFAULT"
    assert calls[0]["request"]["source"] == "arp-x2-bridge"


def test_motion_set_action_missing_action_is_invalid_params():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action", params={})), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "INVALID_PARAMS"


def test_motion_set_action_unknown_action_is_invalid_params():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action",
                              params={"action": "WARP_SPEED"})), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "INVALID_PARAMS"
    # Validation happens BEFORE any service call.
    assert _calls(transport, SET_MC_ACTION) == []


def test_motion_set_action_claims_slot_and_arms_watchdog():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action",
                              params={"action": "STAND_DEFAULT"},
                              cmd_token="ctrl-A")), fake)
    assert node._slot_holder == "ctrl-A"
    assert node._watchdog is not None and node._watchdog._motion_active is True


def test_motion_set_action_controller_busy_when_other_holds():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    node._slot_holder = "ctrl-A"
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_action",
                              params={"action": "STAND_DEFAULT"},
                              cmd_token="ctrl-B")), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "CONTROLLER_BUSY"
    assert _calls(transport, SET_MC_ACTION) == []


# ---- motion.get_action ----


def test_motion_get_action_returns_action_and_status():
    transport = FakeRclpyClient(replies={
        (GET_MC_ACTION, "default"): {
            "code": 0, "msg": "",
            "payload": {"action_desc": "STAND_DEFAULT", "action_status": "running"},
        }
    })
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.get_action")), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert r["data"]["action"] == "STAND_DEFAULT"
    assert r["data"]["action_status"] == "running"


def test_motion_get_action_no_slot_claim():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.get_action")), fake)
    assert node._slot_holder is None


# ---- motion.planning_move ----

LOCOMOTION_VEL = "/aima/mc/locomotion/velocity"


def test_planning_move_publishes_locomotion_velocity():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"forward_velocity": 0.3,
                                      "lateral_velocity": 0.0,
                                      "angular_velocity": 0.0})), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert transport.published[-1]["topic"] == LOCOMOTION_VEL
    assert transport.published[-1]["msg"]["source"] == "arp-x2-bridge"
    assert transport.published[-1]["msg"]["forward_velocity"] == 0.3


def test_planning_move_accepts_short_field_names():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"angular": 0.5})), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert transport.published[-1]["msg"]["angular_velocity"] == 0.5


def test_planning_move_first_command_below_threshold_rejected():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"forward_velocity": 0.05})), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "BELOW_START_THRESHOLD"
    assert "threshold" in r["msg"]
    # Nothing published when rejected.
    assert transport.published == []


def test_planning_move_explicit_zero_stop_allowed_from_rest():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"forward_velocity": 0.0,
                                      "lateral_velocity": 0.0,
                                      "angular_velocity": 0.0})), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert transport.published[-1]["topic"] == LOCOMOTION_VEL


def test_planning_move_low_velocity_allowed_once_started():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    # First clear the threshold to mark locomotion started.
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"forward_velocity": 0.3}, cmd_token="c")), fake)
    # Now a sub-threshold trim command is fine.
    node.on_event(_event(_req("vendor.agibot.x2.motion.planning_move",
                              params={"forward_velocity": 0.05}, cmd_token="c",
                              request_id="req-2")), fake)
    r = _resp(fake)
    assert r["ok"] is True
    assert transport.published[-1]["msg"]["forward_velocity"] == 0.05


# ---- motion.set_neck / get_neck (NOT_IMPLEMENTED_IN_1_0) ----


def test_set_neck_returns_not_implemented():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.set_neck",
                              params={"data": {}})), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "NOT_IMPLEMENTED_IN_1_0"


def test_get_neck_returns_not_implemented():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_event(_req("vendor.agibot.x2.motion.get_neck")), fake)
    r = _resp(fake)
    assert r["ok"] is False
    assert r["code"] == "NOT_IMPLEMENTED_IN_1_0"
