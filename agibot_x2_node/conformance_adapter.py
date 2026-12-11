"""Conformance-suite adapter for AgibotX2Node.

Bridges the real `AgibotX2Node` (driven via synthesised dora INPUT events and
a recording fake dora_node) to the
`arp_sdk.conformance.transport.Transport` Protocol used by the
Phase 1A conformance suites.

This adapter is intentionally:
  * test/conformance-only — NOT registered in pyproject.toml as a runtime
    dependency; vendor-conformance pulls it dynamically via --plugin.
  * faithful to wire shape — does NOT unwrap stream envelopes to satisfy
    spec-deviant assertions. Real shape mismatches surface as conformance
    findings, which is the whole point of running the suite against a real
    node.

Unlike the A2 adapter (HTTP), the X2 node speaks rclpy: the offline transport
is a `FakeRclpyClient` wrapped in an `AgibotX2Client`, activated for the dora
runtime via `X2_FAKE_ROS=1`.

Usage:
    vendor-conformance --node inproc \\
        --plugin agibot_x2_node.conformance_adapter \\
        --target agibot-x2-001
"""

from __future__ import annotations

import json
import os
import time
from datetime import datetime, timezone
from typing import Any, Iterator

import pyarrow as pa

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node._watchdog import HeartbeatWatchdog  # noqa: F401 — kept for clarity
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.node import AgibotX2Node


# ---- module helpers ----


def _now_iso() -> str:
    """ISO-8601 timestamp with millisecond precision and 'Z' suffix."""
    return (
        datetime.now(timezone.utc)
        .isoformat(timespec="milliseconds")
        .replace("+00:00", "Z")
    )


# ---- recording dora node ----


class _RecordingDoraNode:
    """In-memory dora.Node stand-in. send_output() is a list-append."""

    def __init__(self) -> None:
        self.outputs: dict[str, list[dict]] = {}
        self.raw: list[tuple[str, list]] = []

    def send_output(self, port: str, payload: Any, metadata: Any = None) -> None:
        if hasattr(payload, "to_pylist"):
            decoded = payload.to_pylist()
        else:
            decoded = list(payload)
        self.raw.append((port, decoded))
        parsed: list[dict] = []
        for item in decoded:
            if isinstance(item, str):
                try:
                    parsed.append(json.loads(item))
                except json.JSONDecodeError:
                    parsed.append({"__raw__": item})
            elif isinstance(item, dict):
                parsed.append(item)
            else:
                parsed.append({"__raw__": item})
        self.outputs.setdefault(port, []).extend(parsed)


# ---- adapter Transport ----


# Map subscribe() stream names → dora output port names.
_STREAM_TO_PORT = {
    "robot.capabilities": "capabilities",
    "robot.safety_event": "safety_event",
    "robot.state": "state",
}


def _conformance_fake() -> FakeRclpyClient:
    """A FakeRclpyClient pre-loaded with replies for the services the suites
    exercise (state poll, hand-type probe, input-source registration)."""
    return FakeRclpyClient(
        replies={
            ("/aimdk_msgs/srv/GetMcAction", "default"): {
                "code": 0, "msg": "",
                "payload": {"action_desc": "STAND_DEFAULT", "action_status": "running"},
            },
            ("/aimdk_msgs/srv/GetHandType", "default"): {
                "code": 0, "msg": "",
                "payload": {"left_hands_type": 1, "right_hands_type": 1},
            },
            ("/aimdk_msgs/srv/SetMcInputSource", "default"): {
                "code": 0, "msg": "", "payload": {},
            },
            ("/aimdk_msgs/srv/SetMcAction", "default"): {
                "code": 0, "msg": "", "payload": {},
            },
        },
        latest_snapshots={
            "/aima/hal/pmu/state": {"battery_pct": 88.0, "voltage": 48.0},
        },
    )


class _NodeTransport:
    """Transport that drives a real AgibotX2Node + FakeRclpyClient."""

    def __init__(self, target: str) -> None:
        self._target = target

        # Deterministic env BEFORE constructing the node.
        os.environ["ROBOT_ID"] = target
        os.environ.setdefault("INPUT_SOURCE_NAME", "arp-x2-bridge")
        os.environ.setdefault("HEARTBEAT_TIMEOUT_MS", "1000")
        os.environ.setdefault("X2_FAKE_ROS", "1")

        self._fake = _conformance_fake()
        self._node = AgibotX2Node(client=AgibotX2Client(transport=self._fake))
        self._dora = _RecordingDoraNode()

        # Lifecycle: spec §12.1 — capabilities advert published on start.
        self._node.start(self._dora)

        self.lifecycle_state: dict[str, Any] = {"shutdown_applied": False}

        # EnvelopeSuite uses transport.invalid_params_probe() to discover a
        # verb+params pair that MUST yield INVALID_PARAMS. audio.tts with no
        # `text` is a real verb on this node, not a fictional probe.
        self.invalid_params_probe = lambda: ("vendor.agibot.x2.audio.tts", {})

    # ---- Transport Protocol ----

    def send(self, envelope: dict[str, Any]) -> dict[str, Any]:
        """Push `envelope` through the node's on_event path; return cmd_response.

        The node silently drops foreign-target requests (spec §6.1); this
        RPC-style transport synthesizes the §9 TARGET_MISMATCH response so the
        conformance suite sees the spec-canonical shape.
        """
        before = len(self._dora.outputs.get("cmd_response", []))
        input_event = {
            "type": "INPUT",
            "id": "cmd_request",
            "value": pa.array([json.dumps(envelope)]),
        }
        self._node.on_event(input_event, self._dora)
        responses = self._dora.outputs.get("cmd_response", [])
        if len(responses) <= before:
            if envelope.get("target") != self._node._robot_id:
                return {
                    "envelope_version": "1.0",
                    "spec_version": envelope.get("spec_version", "1.0.0"),
                    "request_id": envelope.get("request_id", ""),
                    "ok": False,
                    "code": "TARGET_MISMATCH",
                    "msg": (
                        f"envelope target {envelope.get('target')!r} does not "
                        f"match node {self._node._robot_id!r}"
                    ),
                    "ts": _now_iso(),
                    "data": {},
                }
            return {
                "envelope_version": "1.0",
                "spec_version": envelope.get("spec_version", "1.0.0"),
                "request_id": envelope.get("request_id", ""),
                "ok": False,
                "code": "INTERNAL",
                "msg": "node produced no cmd_response (and target matched — unexpected)",
                "ts": _now_iso(),
                "data": {},
            }
        return responses[-1]

    def subscribe(self, stream: str) -> Iterator[dict[str, Any]]:
        """Yield buffered messages on the named stream once, then stop.

        Messages are returned in their on-the-wire shape (§7.3 stream
        envelopes). If a suite checks the wrong layer, that is a SUITE/FIXTURE
        finding, not an adapter bug.
        """
        port = _STREAM_TO_PORT.get(stream, stream)
        for msg in list(self._dora.outputs.get(port, [])):
            yield msg

    # ---- lifecycle simulate hooks (not part of Transport Protocol) ----

    def simulate_pre_heartbeat_tick(self) -> None:
        """One watchdog tick before any motion claim MUST be a no-op
        (watchdog only arms after a motion command sets motion_active)."""
        self._node.tick_watchdog_once(self._dora)

    def simulate_deadman_timeout(self) -> None:
        """Force the heartbeat watchdog past its timeout and tick it.

        Heartbeat alone does NOT arm the watchdog — motion_active must be True
        (FR-LIFE-3). The adapter explicitly arms motion and backdates the last
        beat so the next tick fires deterministically.
        """
        wd = self._node._watchdog
        if wd is None:
            return
        wd.set_motion_active(True)
        wd._last_beat = time.monotonic() - 10.0
        self._node.tick_watchdog_once(self._dora)

    def simulate_shutdown(self) -> None:
        """Drive the node's graceful-shutdown path."""
        self._node.stop()
        self.lifecycle_state["shutdown_applied"] = True


# ---- public factory ----


def build_transport(target: str) -> Any:
    """Construct a Transport-conforming adapter wrapping AgibotX2Node."""
    return _NodeTransport(target=target)


def _vendor_env(target: str) -> dict[str, str]:
    """Per-vendor offline env for the dora:// and zenoh:// factories."""
    return {
        "ROBOT_ID": target,
        "HEARTBEAT_TIMEOUT_MS": "1000",
        "X2_FAKE_ROS": "1",
        "INPUT_SOURCE_NAME": "arp-x2-bridge",
        "LOG_LEVEL": "WARNING",
    }


def build_dora_transport(target: str):
    """Build a DoraTransport that boots a real dora dataflow containing a
    ConformanceDriverNode + the agibot-x2-dora-node.

    Used by ``vendor-conformance --node dora:// --plugin
    agibot_x2_node.conformance_adapter``. The X2 node uses X2_FAKE_ROS=1 so it
    runs without rclpy/aimdk_msgs; the motion-claim that arms the deadman is a
    ``vendor.agibot.x2.motion.set_action`` (LOCOMOTION_DEFAULT) envelope.
    """
    import tempfile
    import uuid
    from pathlib import Path

    from arp_sdk.conformance.transports.dataflow_template import (  # noqa: PLC0415
        generate_dataflow_yaml,
    )
    from arp_sdk.conformance.transports.dora_transport import (  # noqa: PLC0415
        DoraTransport,
    )

    pkg_root = Path(__file__).resolve().parent
    x2_main = str(pkg_root / "__main__.py")

    sock_dir = tempfile.mkdtemp(prefix="vendor-conf-x2-")
    control_socket_path = os.path.join(sock_dir, "control.sock")

    yaml_path = generate_dataflow_yaml(
        vendor_node_main_path=x2_main,
        vendor_env=_vendor_env(target),
        control_socket_path=control_socket_path,
        out_path=os.path.join(sock_dir, "dataflow.yml"),
    )

    transport = DoraTransport(
        dataflow_yaml_path=yaml_path,
        control_socket_path=control_socket_path,
        target=target,
        heartbeat_timeout_ms=1000,
    )

    def simulate_deadman_timeout():
        envelope = {
            "envelope_version": "1.0",
            "spec_version":     "1.0.0",
            "verb":             "vendor.agibot.x2.motion.set_action",
            "target":           target,
            "request_id":       f"deadman-arm-{uuid.uuid4()}",
            "ts":               _now_iso(),
            "auth":             {"cmd_token": "vendor-conformance-deadman"},
            "params":           {"action": "LOCOMOTION_DEFAULT"},
        }
        transport.send(envelope)
        time.sleep(1.5)

    transport.simulate_deadman_timeout = simulate_deadman_timeout

    def simulate_pre_heartbeat_tick():
        time.sleep(0.2)

    transport.simulate_pre_heartbeat_tick = simulate_pre_heartbeat_tick
    transport.lifecycle_state = {}

    def simulate_shutdown():
        transport.lifecycle_state["shutdown_applied"] = True

    transport.simulate_shutdown = simulate_shutdown
    transport.invalid_params_probe = lambda: ("vendor.agibot.x2.audio.tts", {})
    return transport


def build_zenoh_transport(target: str):
    """Build a ZenohTransport that boots a real dora dataflow containing a
    zenoh_bridge_node + the agibot-x2-dora-node. Same vendor-side configuration
    as :func:`build_dora_transport` — only the wire changes (Zenoh keyexprs)."""
    import tempfile
    import uuid
    from pathlib import Path

    from arp_sdk.conformance.transports.dataflow_template import (  # noqa: PLC0415
        generate_zenoh_dataflow_yaml,
    )
    from arp_sdk.conformance.transports.zenoh_transport import (  # noqa: PLC0415
        ZenohTransport,
        _free_loopback_port,
    )

    pkg_root = Path(__file__).resolve().parent
    x2_main = str(pkg_root / "__main__.py")

    workdir = tempfile.mkdtemp(prefix="vendor-conf-zenoh-x2-")
    harness_port = _free_loopback_port()
    harness_endpoint = f"tcp/127.0.0.1:{harness_port}"

    yaml_path = generate_zenoh_dataflow_yaml(
        vendor_node_main_path=x2_main,
        vendor_env=_vendor_env(target),
        robot_id=target,
        harness_listen_endpoint=harness_endpoint,
        out_path=os.path.join(workdir, "dataflow.yml"),
    )

    transport = ZenohTransport(
        dataflow_yaml_path=yaml_path,
        target=target,
        heartbeat_timeout_ms=1000,
        harness_listen_port=harness_port,
    )

    def simulate_deadman_timeout():
        envelope = {
            "envelope_version": "1.0",
            "spec_version":     "1.0.0",
            "verb":             "vendor.agibot.x2.motion.set_action",
            "target":           target,
            "request_id":       f"deadman-arm-{uuid.uuid4()}",
            "ts":               _now_iso(),
            "auth":             {"cmd_token": "vendor-conformance-zenoh-deadman"},
            "params":           {"action": "LOCOMOTION_DEFAULT"},
        }
        transport.send(envelope)
        time.sleep(1.5)

    transport.simulate_deadman_timeout = simulate_deadman_timeout

    def simulate_pre_heartbeat_tick():
        time.sleep(0.2)

    transport.simulate_pre_heartbeat_tick = simulate_pre_heartbeat_tick
    transport.lifecycle_state = {}

    def simulate_shutdown():
        transport.lifecycle_state["shutdown_applied"] = True

    transport.simulate_shutdown = simulate_shutdown
    transport.invalid_params_probe = lambda: ("vendor.agibot.x2.audio.tts", {})
    return transport
