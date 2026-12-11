"""Tests for AgibotX2Node envelope-layer behavior (ported from A2).

Focused on spec §7.1 request_id dedup: two cmd_request envelopes with
identical request_ids inside the 5-minute window MUST yield byte-for-byte
identical responses (including the original `ts`), without re-invoking the
verb handler.

The X2 node speaks rclpy, so the injected fake is a FakeRclpyClient
(wrapped in an AgibotX2Client) and re-invocation is observed via
`fake.service_calls` rather than A2's `http.posts`.
"""

from __future__ import annotations

import json
import os

import pyarrow as pa

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.node import AgibotX2Node


# ---- helpers ----


class _FakeDoraNode:
    def __init__(self) -> None:
        self.sent: list[tuple[str, list]] = []

    def send_output(self, port: str, payload, metadata=None):
        decoded = payload.to_pylist()
        self.sent.append((port, decoded))


def _make_node(fake: FakeRclpyClient) -> AgibotX2Node:
    os.environ["ROBOT_ID"] = "agibot-x2-test"
    os.environ["HEARTBEAT_TIMEOUT_MS"] = "1000"
    return AgibotX2Node(client=AgibotX2Client(transport=fake))


def _envelope(verb: str, *, request_id: str, target: str = "agibot-x2-test") -> dict:
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": target,
        "request_id": request_id,
        "ts": "2026-05-21T00:00:00Z",
        "auth": {},
        "params": {},
    }


def _input_event(envelope: dict) -> dict:
    return {
        "type": "INPUT",
        "id": "cmd_request",
        "value": pa.array([json.dumps(envelope)]),
    }


def _responses(fake: _FakeDoraNode) -> list[dict]:
    return [json.loads(d[0]) for port, d in fake.sent if port == "cmd_response"]


# ---- spec §7.1 dedup ----


def test_request_id_dedup_returns_cached_response():
    """Spec §7.1: second send with same request_id MUST return identical response."""
    node = _make_node(FakeRclpyClient())
    fake = _FakeDoraNode()
    env = _envelope("robot.heartbeat", request_id="dup-001")

    node.on_event(_input_event(env), fake)
    node.on_event(_input_event(env), fake)

    responses = _responses(fake)
    assert len(responses) == 2, "expected one response per call"
    # Byte-for-byte equal (including `ts`) — the second call MUST return the
    # cached response from the first, not re-execute the handler.
    assert responses[0] == responses[1], (
        f"dedup violated: first={responses[0]!r}, second={responses[1]!r}"
    )


def test_request_id_dedup_does_not_reinvoke_handler():
    """Duplicate request_id MUST NOT trigger another vendor service call."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()
    env = _envelope("robot.estop", request_id="dup-002")

    node.on_event(_input_event(env), fake)
    calls_after_first = len(transport.service_calls)
    node.on_event(_input_event(env), fake)
    calls_after_second = len(transport.service_calls)

    assert calls_after_first > 0, "estop should make a service call on first invoke"
    assert calls_after_second == calls_after_first, (
        "second on_event for duplicate request_id triggered another service call; "
        "handler MUST NOT be re-invoked"
    )


def test_distinct_request_ids_get_distinct_responses():
    """Two heartbeats with distinct request_ids both reach the handler."""
    node = _make_node(FakeRclpyClient())
    fake = _FakeDoraNode()

    node.on_event(_input_event(_envelope("robot.heartbeat", request_id="r-a")), fake)
    node.on_event(_input_event(_envelope("robot.heartbeat", request_id="r-b")), fake)

    responses = _responses(fake)
    assert len(responses) == 2
    assert responses[0]["request_id"] == "r-a"
    assert responses[1]["request_id"] == "r-b"


def test_empty_request_id_skips_dedup():
    """Missing/empty request_id MUST NOT collapse into a single cached response."""
    transport = FakeRclpyClient()
    node = _make_node(transport)
    fake = _FakeDoraNode()

    node.on_event(_input_event(_envelope("robot.estop", request_id="")), fake)
    calls_after_first = len(transport.service_calls)
    node.on_event(_input_event(_envelope("robot.estop", request_id="")), fake)
    calls_after_second = len(transport.service_calls)

    # Without dedup the second estop MUST still call the vendor service.
    assert calls_after_second > calls_after_first, (
        "empty request_id was treated as duplicate; spec §7.1 requires a "
        "caller-generated UUID v4 — empty IDs are caller bugs, not dedup keys"
    )


def test_foreign_target_silently_dropped():
    """Spec §6.1: cmd_request for a different robot_id is silently dropped."""
    node = _make_node(FakeRclpyClient())
    fake = _FakeDoraNode()
    env = _envelope("robot.heartbeat", request_id="r-foreign", target="some-other-robot")

    node.on_event(_input_event(env), fake)

    assert _responses(fake) == [], "foreign-target request must not produce a response"


def test_spec_major_mismatch_rejected():
    """Spec §7.1: spec_version with an unsupported major is rejected."""
    node = _make_node(FakeRclpyClient())
    fake = _FakeDoraNode()
    env = _envelope("robot.heartbeat", request_id="r-major")
    env["spec_version"] = "2.0.0"

    node.on_event(_input_event(env), fake)

    responses = _responses(fake)
    assert len(responses) == 1
    assert responses[0]["ok"] is False
    assert responses[0]["code"] == "SPEC_MAJOR_MISMATCH"


def test_unknown_verb_returns_verb_unsupported():
    node = _make_node(FakeRclpyClient())
    fake = _FakeDoraNode()
    env = _envelope("vendor.agibot.x2.motion.does_not_exist", request_id="r-unk")

    node.on_event(_input_event(env), fake)

    responses = _responses(fake)
    assert len(responses) == 1
    assert responses[0]["ok"] is False
    assert responses[0]["code"] == "VERB_UNSUPPORTED"
