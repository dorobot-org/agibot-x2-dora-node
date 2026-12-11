"""Offline FakeRclpyClient — the contract every unit test asserts against.

Records publishes, answers service calls from a configurable reply table,
and serves latest() snapshots from a configurable topic-snapshot table.
Activated for the dora runtime via X2_FAKE_ROS=1 in main(); also re-exported
from tests/fakes.py.

Mode-C safety: this module imports only stdlib. No rclpy, no dora.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple


@dataclass
class FakeRclpyResponse:
    """Mirrors AgibotX2Response — the minimal surface real code consumes."""
    code: int = 0
    msg: str = ""
    payload: Dict[str, Any] = field(default_factory=dict)
    trace_id: Optional[str] = None


@dataclass
class FakeRclpyClient:
    """In-memory stand-in for AgibotX2Client.

    Tests configure:
      - .replies: dict keyed by (service_name, "default" | request_hash)
        Each value is dict with {code, msg, payload}.
      - .latest_snapshots: dict topic -> last cached message dict.
      - .raises: an exception to raise from the next service/publish call.

    Tests assert against:
      - .service_calls: ordered list of {service, request} dicts.
      - .published: ordered list of {topic, msg} dicts.
      - .subscriptions: dict topic -> callable callback registered.
    """
    replies: Dict[Tuple[str, str], Dict[str, Any]] = field(default_factory=dict)
    latest_snapshots: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    service_calls: List[Dict[str, Any]] = field(default_factory=list)
    published: List[Dict[str, Any]] = field(default_factory=list)
    subscriptions: Dict[str, Callable[[dict], None]] = field(default_factory=dict)
    raises: Optional[BaseException] = None

    def call_service(self, service: str, request: dict, *,
                     timeout: float = 5.0) -> FakeRclpyResponse:
        if self.raises is not None:
            exc, self.raises = self.raises, None
            raise exc
        self.service_calls.append({"service": service, "request": dict(request or {})})
        key = (service, "default")
        body = self.replies.get(key, {"code": 0, "msg": "", "payload": {}})
        return FakeRclpyResponse(
            code=int(body.get("code", 0)),
            msg=str(body.get("msg", "")),
            payload=dict(body.get("payload", {})),
            trace_id=body.get("trace_id"),
        )

    def publish(self, topic: str, msg: dict) -> None:
        if self.raises is not None:
            exc, self.raises = self.raises, None
            raise exc
        self.published.append({"topic": topic, "msg": dict(msg or {})})

    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None:
        if self.raises is not None:
            exc, self.raises = self.raises, None
            raise exc
        self.subscriptions[topic] = callback

    def latest(self, topic: str) -> Optional[dict]:
        snap = self.latest_snapshots.get(topic)
        return dict(snap) if snap is not None else None

    def health_check(self) -> bool:
        return True

    def close(self) -> None:
        pass
