"""Shared test harness for AgibotX2Node verb tests.

Builds a node with an injected FakeRclpyClient and drives cmd_request
envelopes through on_event, returning the decoded cmd_response.
"""

from __future__ import annotations

import json
import os

import pyarrow as pa

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.node import AgibotX2Node

ROBOT_ID = "agibot-x2-test"


class FakeDoraNode:
    def __init__(self) -> None:
        self.sent: list[tuple[str, list]] = []

    def send_output(self, port: str, payload, metadata=None):
        self.sent.append((port, payload.to_pylist()))


def make_node(fake: FakeRclpyClient | None = None, **env_overrides) -> AgibotX2Node:
    env = {"ROBOT_ID": ROBOT_ID, "HEARTBEAT_TIMEOUT_MS": "1000"}
    env.update(env_overrides)
    for k, v in env.items():
        os.environ[k] = v
    transport = fake if fake is not None else FakeRclpyClient()
    return AgibotX2Node(client=AgibotX2Client(transport=transport))


def request(verb: str, *, params: dict | None = None, request_id: str = "req-1",
            cmd_token: str | None = None) -> dict:
    auth: dict = {}
    if cmd_token is not None:
        auth["cmd_token"] = cmd_token
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "verb": verb,
        "target": ROBOT_ID,
        "request_id": request_id,
        "ts": "2026-05-21T00:00:00Z",
        "auth": auth,
        "params": params or {},
    }


def event(envelope: dict) -> dict:
    return {"type": "INPUT", "id": "cmd_request",
            "value": pa.array([json.dumps(envelope)])}


def send(node: AgibotX2Node, verb: str, **kw) -> dict:
    fake = FakeDoraNode()
    node.on_event(event(request(verb, **kw)), fake)
    for port, decoded in reversed(fake.sent):
        if port == "cmd_response":
            return json.loads(decoded[0])
    raise AssertionError("no cmd_response published")
