"""AgibotX2Client — the seam between AgibotX2Node and the ROS 2 graph.

A duck-typed wrapper: tests pass a `FakeRclpyClient` (no rclpy install);
production wires a `_RealRclpyTransport` that owns an rclpy.Node and a
MultiThreadedExecutor on a daemon thread.

The real transport is built lazily on first use; importing this module
does NOT import rclpy. That keeps Mode C (library only, no dora, no ROS)
viable for offline analysis.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Optional, Protocol

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Error taxonomy
# ---------------------------------------------------------------------------

class AgibotX2Error(Exception):
    """Transport-level failure (ROS disconnected, timeout, marshalling error)."""


class AgibotX2ServiceError(Exception):
    """X2 service responded with a non-zero ResponseHeader.code."""

    def __init__(self, code: int, msg: str, trace_id: Optional[str]) -> None:
        super().__init__(f"[x2:{code}] {msg}")
        self.code = code
        self.msg = msg
        self.trace_id = trace_id


@dataclass
class AgibotX2Response:
    code: int
    msg: str
    payload: Dict[str, Any] = field(default_factory=dict)
    trace_id: Optional[str] = None


# ---------------------------------------------------------------------------
# Transport protocol — both FakeRclpyClient and _RealRclpyTransport implement it
# ---------------------------------------------------------------------------

class _Transport(Protocol):
    def call_service(self, service: str, request: dict, *,
                     timeout: float = 5.0) -> Any: ...
    def publish(self, topic: str, msg: dict) -> None: ...
    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None: ...
    def latest(self, topic: str) -> Optional[dict]: ...
    def health_check(self) -> bool: ...
    def close(self) -> None: ...


# ---------------------------------------------------------------------------
# Client — calls into the transport, normalises responses to AgibotX2Response
# ---------------------------------------------------------------------------

class AgibotX2Client:
    def __init__(
        self,
        *,
        transport: Optional[_Transport] = None,
        ros_domain_id: int = 0,
        timeout: float = 5.0,
    ) -> None:
        self._timeout = timeout
        self._ros_domain_id = ros_domain_id
        self._transport = transport  # if None, lazily build real on first use
        self._lock = threading.Lock()

    def _ensure_transport(self) -> _Transport:
        if self._transport is None:
            self._transport = _build_real_transport(self._ros_domain_id, self._timeout)
        return self._transport

    def call_service(self, service: str, request: dict, *,
                     timeout: Optional[float] = None) -> AgibotX2Response:
        try:
            raw = self._ensure_transport().call_service(
                service, request or {},
                timeout=timeout if timeout is not None else self._timeout,
            )
        except (AgibotX2Error, AgibotX2ServiceError):
            raise
        except Exception as exc:  # noqa: BLE001
            raise AgibotX2Error(f"service {service} failed: {exc}") from exc

        code = int(getattr(raw, "code", 0))
        msg = str(getattr(raw, "msg", ""))
        payload = dict(getattr(raw, "payload", {}) or {})
        trace_id = getattr(raw, "trace_id", None)
        if code != 0:
            raise AgibotX2ServiceError(code, msg, trace_id)
        return AgibotX2Response(code=code, msg=msg, payload=payload, trace_id=trace_id)

    def publish(self, topic: str, msg: dict) -> None:
        try:
            self._ensure_transport().publish(topic, msg)
        except Exception as exc:  # noqa: BLE001
            raise AgibotX2Error(f"publish to {topic} failed: {exc}") from exc

    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None:
        self._ensure_transport().subscribe(topic, callback)

    def latest(self, topic: str) -> Optional[dict]:
        return self._ensure_transport().latest(topic)

    def health_check(self) -> bool:
        try:
            return bool(self._ensure_transport().health_check())
        except Exception:  # noqa: BLE001
            return False

    def close(self) -> None:
        if self._transport is not None and hasattr(self._transport, "close"):
            try:
                self._transport.close()
            except Exception as exc:  # noqa: BLE001
                logger.warning("transport close raised: %s", exc)


# ---------------------------------------------------------------------------
# Real rclpy transport — lazy import, only loaded if X2_FAKE_ROS != "1"
# ---------------------------------------------------------------------------

def _build_real_transport(ros_domain_id: int, timeout: float) -> _Transport:
    """Construct the real rclpy-backed transport. Imports rclpy lazily."""
    from agibot_x2_node.client._rclpy_real import RealRclpyTransport
    return RealRclpyTransport(ros_domain_id=ros_domain_id, timeout=timeout)
