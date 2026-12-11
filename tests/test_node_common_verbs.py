"""Tests for AgibotX2Node common verbs (ported + adapted from A2).

Exercises the four common verbs (get_capabilities, heartbeat, estop,
release_control) by feeding the node synthesised INPUT events. Vendor
service calls are intercepted via FakeRclpyClient and asserted against
`fake.service_calls` (ordered list of {service, request} dicts).

X2 safe-stop semantics (spec §8.1, AimDK §5.1.1):
  - estop           → SetMcAction(PASSIVE_DEFAULT)  (torque off)
  - release_control → SetMcAction(DAMPING_DEFAULT)  (upright damping)
"""

from __future__ import annotations

import json
import os
from typing import Any

import pyarrow as pa

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.node import AgibotX2Node

SET_MC_ACTION = "/aimdk_msgs/srv/SetMcAction"


# ---- helpers ----


class _FakeDoraNode:
    """Minimal dora Node stand-in. Records send_output calls."""

    def __init__(self) -> None:
        self.sent: list[tuple[str, list]] = []

    def send_output(self, port: str, payload, metadata=None):
        decoded = payload.to_pylist()
        self.sent.append((port, decoded))


def _make_node(fake: FakeRclpyClient | None = None, **env_overrides) -> AgibotX2Node:
    """Construct a node with sensible env defaults + an injected rclpy fake."""
    env_defaults = {
        "ROBOT_ID": "agibot-x2-test",
        "HEARTBEAT_TIMEOUT_MS": "1000",
    }
    env_defaults.update(env_overrides)
    for k, v in env_defaults.items():
        os.environ[k] = v
    transport = fake if fake is not None else FakeRclpyClient()
    return AgibotX2Node(client=AgibotX2Client(transport=transport))


def _request_envelope(
    verb: str,
    *,
    target: str = "agibot-x2-test",
    params: dict | None = None,
    spec_version: str = "1.0.0",
    request_id: str = "req-1",
    trace_id: str | None = None,
    auth: dict | None = None,
) -> dict:
    env: dict[str, Any] = {
        "envelope_version": "1.0",
        "spec_version": spec_version,
        "verb": verb,
        "target": target,
        "request_id": request_id,
        "ts": "2026-05-21T00:00:00Z",
        "auth": {} if auth is None else auth,
        "params": params or {},
    }
    if trace_id is not None:
        env["trace_id"] = trace_id
    return env


def _input_event(envelope: dict) -> dict:
    return {
        "type": "INPUT",
        "id": "cmd_request",
        "value": pa.array([json.dumps(envelope)]),
    }


def _extract_response(fake_node: _FakeDoraNode) -> dict:
    for port, decoded in reversed(fake_node.sent):
        if port == "cmd_response":
            return json.loads(decoded[0])
    raise AssertionError("no cmd_response published")


def _set_action_calls(fake: FakeRclpyClient) -> list[dict]:
    return [c for c in fake.service_calls if c["service"] == SET_MC_ACTION]


# ---- get_capabilities ----


def test_get_capabilities_returns_required_fields():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.get_capabilities")), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["code"] == "0"
    data = response["data"]
    for field in ("spec_version", "robot_id", "vendor", "model", "node_version", "commands"):
        assert field in data, f"missing field: {field}"
    assert data["vendor"] == "agibot"
    assert data["model"] == "x2"
    assert data["robot_id"] == "agibot-x2-test"


def test_get_capabilities_lists_four_common_verbs():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.get_capabilities")), fake)
    response = _extract_response(fake)
    verbs = {c["verb"] for c in response["data"]["commands"]}
    assert {"robot.get_capabilities", "robot.heartbeat",
            "robot.estop", "robot.release_control"}.issubset(verbs)


# ---- heartbeat ----


def test_heartbeat_returns_deadline_ms():
    node = _make_node(HEARTBEAT_TIMEOUT_MS="1500")
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.heartbeat")), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["data"]["ok"] is True
    assert response["data"]["deadline_ms"] == 1500
    assert isinstance(response["data"]["deadline_ms"], int)


def test_heartbeat_idempotent():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.heartbeat", request_id="r1")), fake)
    node.on_event(_input_event(_request_envelope("robot.heartbeat", request_id="r2")), fake)
    responses = [json.loads(d[0]) for port, d in fake.sent if port == "cmd_response"]
    assert len(responses) == 2
    assert all(r["ok"] for r in responses)


# ---- estop ----


def test_estop_returns_applied():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.estop")), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["data"]["applied"] is True


def test_estop_invokes_set_mc_action_passive_default():
    """estop MUST trigger SetMcAction(PASSIVE_DEFAULT) on the motion service."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.estop", params={"reason": "test"})), fake)
    calls = _set_action_calls(transport)
    assert len(calls) >= 1
    assert calls[-1]["request"]["action_desc"] == "PASSIVE_DEFAULT"


def test_estop_publishes_safety_event():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.estop", params={"reason": "boom"})), fake)
    events = [json.loads(d[0]) for port, d in fake.sent if port == "safety_event"]
    assert len(events) == 1
    assert events[0]["payload"]["kind"] == "estop_engaged"
    assert events[0]["payload"]["reason"] == "boom"


def test_estop_idempotent():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.estop", request_id="r1")), fake)
    node.on_event(_input_event(_request_envelope("robot.estop", request_id="r2")), fake)
    responses = [json.loads(d[0]) for port, d in fake.sent if port == "cmd_response"]
    assert all(r["ok"] for r in responses)


def test_estop_clears_slot_holder():
    transport = FakeRclpyClient()
    node = _make_node(transport)
    node._slot_holder = "some-controller"
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.estop")), fake)
    assert node._slot_holder is None


# ---- release_control ----


def test_release_control_noop_when_no_slot_holder():
    """If no one holds the slot, release_control returns applied=True (no-op)."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.release_control")), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["data"]["applied"] is True
    # No slot → no safe-stop service call.
    assert _set_action_calls(transport) == []


def test_release_control_invokes_damping_default_when_caller_holds():
    """release_control by the slot holder drops the slot via DAMPING_DEFAULT."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    # caller_id derives from auth.cmd_token (falls back to request_id).
    node._slot_holder = "ctrl-1"
    env = _request_envelope("robot.release_control", request_id="r-rel",
                            auth={"cmd_token": "ctrl-1"})
    node.on_event(_input_event(env), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["data"]["applied"] is True
    assert node._slot_holder is None
    calls = _set_action_calls(transport)
    assert len(calls) == 1
    assert calls[-1]["request"]["action_desc"] == "DAMPING_DEFAULT"


def test_release_control_rejected_when_caller_does_not_hold():
    """A caller who does not hold the slot gets applied=False, slot untouched."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    node._slot_holder = "ctrl-1"
    env = _request_envelope("robot.release_control", auth={"cmd_token": "ctrl-2"})
    node.on_event(_input_event(env), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["data"]["applied"] is False
    assert node._slot_holder == "ctrl-1"
    assert _set_action_calls(transport) == []


def test_release_control_with_null_auth_is_noop():
    """envelope with `auth: null` (JSON null) does not crash; returns applied=True."""
    node = _make_node()
    fake = _FakeDoraNode()
    env = _request_envelope("robot.release_control")
    env["auth"] = None  # explicit null, distinct from missing
    node.on_event(_input_event(env), fake)
    response = _extract_response(fake)
    assert response["ok"] is True
    assert response["code"] == "0"
    assert response["data"]["applied"] is True


# ---- envelope-layer ----


def test_target_mismatch_drops_silently():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(
        _input_event(_request_envelope("robot.heartbeat", target="some-other-robot")),
        fake,
    )
    responses = [d for port, d in fake.sent if port == "cmd_response"]
    assert responses == []


def test_spec_major_mismatch_returns_error():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(
        _input_event(_request_envelope("robot.heartbeat", spec_version="2.0.0")),
        fake,
    )
    response = _extract_response(fake)
    assert response["ok"] is False
    assert response["code"] == "SPEC_MAJOR_MISMATCH"


def test_unknown_verb_returns_verb_unsupported():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.unknown")), fake)
    response = _extract_response(fake)
    assert response["ok"] is False
    assert response["code"] == "VERB_UNSUPPORTED"


def test_trace_id_echoed():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(
        _input_event(_request_envelope("robot.heartbeat", trace_id="tr-99")),
        fake,
    )
    response = _extract_response(fake)
    assert response.get("trace_id") == "tr-99"


def test_non_input_events_ignored():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event({"type": "STOP"}, fake)
    assert fake.sent == []


# ---- advert sanity (kept from A2, adapted to x2 namespace) ----


def test_capabilities_advert_lists_all_vendor_verbs():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.get_capabilities")), fake)
    response = _extract_response(fake)
    verbs = {c["verb"] for c in response["data"]["commands"]}
    expected_vendor_verbs = {
        "vendor.agibot.x2.motion.set_action",
        "vendor.agibot.x2.motion.get_action",
        "vendor.agibot.x2.motion.planning_move",
        "vendor.agibot.x2.motion.set_neck",
        "vendor.agibot.x2.motion.get_neck",
        "vendor.agibot.x2.motion.set_hand",
        "vendor.agibot.x2.motion.get_hand",
        "vendor.agibot.x2.safety.get_emergency",
        "vendor.agibot.x2.safety.get_alerts",
        "vendor.agibot.x2.safety.clear_alert",
        "vendor.agibot.x2.bms.get_state",
        "vendor.agibot.x2.light.set",
        "vendor.agibot.x2.light.get",
        "vendor.agibot.x2.audio.tts",
        "vendor.agibot.x2.audio.stop",
        "vendor.agibot.x2.system.get_state",
        "vendor.agibot.x2.state.get_snapshot",
        "vendor.agibot.x2.diagnostics.ping",
    }
    missing = expected_vendor_verbs - verbs
    assert not missing, f"missing vendor verbs in advert: {missing}"


def test_capabilities_advert_total_command_count():
    """4 common + 18 vendor = 22 verbs in the advert."""
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.get_capabilities")), fake)
    response = _extract_response(fake)
    commands = response["data"]["commands"]
    assert len(commands) == 22, f"expected 22 verbs, got {len(commands)}"


def test_capabilities_advert_has_sdk_version():
    node = _make_node()
    fake = _FakeDoraNode()
    node.on_event(_input_event(_request_envelope("robot.get_capabilities")), fake)
    response = _extract_response(fake)
    assert response["data"].get("sdk_version") == "0.9.0"
