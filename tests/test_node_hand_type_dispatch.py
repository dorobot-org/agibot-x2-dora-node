"""Hand-type-aware dispatch — set_hand and get_hand route based on the
cached HandType per side (design spec §6).

Error envelope follows SPEC-VENDOR-NODE-V1 §9 (flat shape): top-level
`code`/`msg`, with structured detail in `data`.
"""

from __future__ import annotations

import json

import pyarrow as pa
import pytest

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.client.types import HandType
from agibot_x2_node.node import AgibotX2Node


@pytest.fixture
def node_with_hands(monkeypatch):
    """Node with an injected FakeRclpyClient and a configurable hand-type cache."""
    monkeypatch.setenv("ROBOT_ID", "agibot-x2-test")
    node = AgibotX2Node(client=AgibotX2Client(transport=FakeRclpyClient()))
    node._hand_type_left = HandType.DEXTEROUS
    node._hand_type_right = HandType.DEXTEROUS
    return node


def _send(node, envelope):
    sent = []

    class _F:
        @staticmethod
        def send_output(output_id, payload, meta=None):
            sent.append({"id": output_id, "payload": payload})

    node.on_event({"type": "INPUT", "id": "cmd_request",
                   "value": pa.array([json.dumps(envelope)])}, _F)
    for f in sent:
        if f["id"] == "cmd_response":
            return json.loads(f["payload"].to_pylist()[0])
    raise AssertionError("no cmd_response emitted")


def _env(verb, params, request_id="r"):
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": "agibot-x2-test",
        "request_id": request_id,
        "ts": "2026-06-11T00:00:00Z",
        "auth": {},
        "params": params,
    }


def test_set_hand_dexterous_to_dex_side(node_with_hands):
    r = _send(node_with_hands, _env(
        "vendor.agibot.x2.motion.set_hand",
        {"data": {"left": {"agi_hand": {"finger": {
            "pos": [0, 0, 0, 0, 0, 0], "toq": [0, 0, 0, 0, 0, 0]}}}}},
    ))
    assert r["ok"] is True
    assert r["data"]["applied"]["left"] is True


def test_set_hand_gripper_to_gripper_side(node_with_hands):
    node_with_hands._hand_type_right = HandType.GRIPPER
    r = _send(node_with_hands, _env(
        "vendor.agibot.x2.motion.set_hand",
        {"data": {"right": {"gripper": {"aperture": 0.5, "effort": 0.0}}}},
    ))
    assert r["ok"] is True
    assert r["data"]["applied"]["right"] is True


def test_set_hand_variant_mismatch_rejected(node_with_hands):
    """Right side is dexterous but caller sent a gripper payload."""
    r = _send(node_with_hands, _env(
        "vendor.agibot.x2.motion.set_hand",
        {"data": {"right": {"gripper": {"aperture": 0.5, "effort": 0.0}}}},
    ))
    assert r["ok"] is False
    assert r["code"] == "INVALID_PARAMS"
    assert r["data"].get("expected_variant") == "agi_hand"


def test_set_hand_hardware_absent(node_with_hands):
    node_with_hands._hand_type_left = HandType.NONE
    r = _send(node_with_hands, _env(
        "vendor.agibot.x2.motion.set_hand",
        {"data": {"left": {"agi_hand": {"finger": {"pos": [0] * 6, "toq": [0] * 6}}}}},
    ))
    assert r["ok"] is False
    assert r["code"] == "HARDWARE_ABSENT"


def test_set_hand_ambiguous_variant_rejected(node_with_hands):
    r = _send(node_with_hands, _env(
        "vendor.agibot.x2.motion.set_hand",
        {"data": {"left": {
            "agi_hand": {"finger": {"pos": [0] * 6, "toq": [0] * 6}},
            "gripper": {"aperture": 0.5, "effort": 0.0},
        }}},
    ))
    assert r["ok"] is False
    assert r["code"] == "INVALID_PARAMS"
    assert "ambiguous" in r["msg"].lower()


def test_get_hand_reports_per_side_hand_type(node_with_hands):
    node_with_hands._hand_type_left = HandType.DEXTEROUS
    node_with_hands._hand_type_right = HandType.GRIPPER
    r = _send(node_with_hands, _env("vendor.agibot.x2.motion.get_hand", {}))
    assert r["ok"] is True
    assert r["data"]["left"]["hand_type"] == "dexterous"
    assert r["data"]["right"]["hand_type"] == "gripper"
    assert "agi_hand" in r["data"]["left"]
    assert "gripper" in r["data"]["right"]
