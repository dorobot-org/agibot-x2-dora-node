"""Real rclpy-backed transport.

Imports rclpy lazily on construction. Tests substitute FakeRclpyClient
and never load this module; production loads it via
agibot_x2_node.client.rclpy._build_real_transport.

Marshalling note: each X2 service has a typed request/response (e.g.
SetMcAction request is `RequestHeader header + string source +
McActionCommand command`). The marshalling helpers below convert
dict-shaped Python payloads into the right aimdk_msgs object and the
response back into a dict — concentrated in one place so the rest of
the node stays dict-typed and testable without ROS.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Optional

logger = logging.getLogger(__name__)


@dataclass
class _CachedResponse:
    code: int = 0
    msg: str = ""
    payload: Dict[str, Any] = field(default_factory=dict)
    trace_id: Optional[str] = None


class RealRclpyTransport:
    """Owns rclpy lifecycle for this process.

    Single rclpy.init() per process; one rclpy.Node; one
    MultiThreadedExecutor spinning on a daemon thread. Service clients,
    publishers, and subscriptions are built lazily and cached.

    Marshalling responsibilities are concentrated in _build_request,
    _parse_response, and _build_publish_msg. Each adds a new
    branch when a new X2 service or topic is needed; the rest of the
    node stays dict-typed.
    """

    def __init__(self, *, ros_domain_id: int = 0, timeout: float = 5.0) -> None:
        import rclpy
        from rclpy.executors import MultiThreadedExecutor

        # rclpy.init is idempotent across processes; guard for tests that
        # construct multiple transports.
        try:
            rclpy.init(domain_id=ros_domain_id)
        except Exception:
            # already initialised in this process
            pass

        self._rclpy = rclpy
        self._node = rclpy.Node("agibot_x2_dora_node")
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._node)
        self._executor_thread = threading.Thread(
            target=self._executor.spin, daemon=True, name="x2-rclpy-executor",
        )
        self._executor_thread.start()

        self._timeout = timeout
        self._service_clients: Dict[str, Any] = {}
        self._publishers: Dict[str, Any] = {}
        self._latest: Dict[str, Dict[str, Any]] = {}
        self._latest_lock = threading.Lock()
        self._lock = threading.Lock()

    # ---- service ----

    def call_service(self, service: str, request: dict, *,
                     timeout: float = 5.0) -> _CachedResponse:
        with self._lock:
            client = self._get_or_create_client(service)
        ros_req = self._build_request(service, request)
        future = client.call_async(ros_req)
        # The executor is already spinning; block until done or timeout.
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.005)
        if not future.done():
            return _CachedResponse(code=-1, msg=f"timeout calling {service}")
        return self._parse_response(service, future.result())

    def _get_or_create_client(self, service: str) -> Any:
        client = self._service_clients.get(service)
        if client is not None:
            return client
        srv_type = _resolve_srv_type(service)
        client = self._node.create_client(srv_type, service)
        if not client.wait_for_service(timeout_sec=self._timeout):
            raise RuntimeError(f"service {service} not available")
        self._service_clients[service] = client
        return client

    def _build_request(self, service: str, payload: dict) -> Any:
        """Translate a dict-shaped payload into the X2 service's request type.

        DRAFT pinned at bring-up: the basic-controls branches are filled
        best-effort from the AimDK docs. **Confirm every field name against
        `ros2 interface show <type>` on the X2 dev unit** before trusting them
        (docs/real-hardware-setup.md Step 2) — a field-name mismatch is the
        single most likely bring-up failure. Branches that raise are not yet
        pinned; wire them with the same pattern (docs/bring-up.md).
        """
        srv = _resolve_srv_type(service)
        req = srv.Request()
        p = payload or {}

        if service == "/aimdk_msgs/srv/SetMcAction":
            # SetMcAction.Request: header + string source + McActionCommand command.
            req.source = str(p.get("source", ""))
            # action_desc lives on the nested McActionCommand. If your build
            # exposes it flat (req.action_desc), move this up one level.
            req.command.action_desc = str(p["action_desc"])
        elif service in ("/aimdk_msgs/srv/GetMcAction", "/aimdk_msgs/srv/GetHandType"):
            pass  # empty request
        elif service == "/aimdk_msgs/srv/SetMcInputSource":
            # action: "ADD" | "DELETE"; input_source: McInputSource(name, priority, timeout)
            req.action = str(p.get("action", "ADD"))
            src = p.get("input_source", {}) or {}
            req.input_source.name = str(src.get("name", ""))
            if "priority" in src:
                req.input_source.priority = int(src["priority"])
            if "timeout" in src:
                req.input_source.timeout = int(src["timeout"])
        else:
            raise NotImplementedError(
                f"_build_request for {service} not yet pinned — see docs/bring-up.md"
            )
        return req

    def _parse_response(self, service: str, ros_resp: Any) -> _CachedResponse:
        header = getattr(ros_resp, "response", None) or getattr(ros_resp, "reponse", None)
        # X2 spec sometimes spells it 'reponse' (typo confirmed in
        # endeffector.html and joint_control.html); accept either.
        code = int(getattr(header, "code", 0)) if header is not None else 0
        msg = str(getattr(header, "msg", "") or "")
        trace_id = getattr(header, "trace_id", None) or None

        # Service-specific payload extraction. DRAFT — confirm field names on
        # the unit. getattr fallbacks degrade a missing field to a default
        # rather than crashing the event loop.
        payload: Dict[str, Any] = {}
        if service == "/aimdk_msgs/srv/GetMcAction":
            payload = {
                "action_desc": getattr(ros_resp, "action_desc", ""),
                "action_status": getattr(ros_resp, "action_status", "unknown"),
            }
        elif service == "/aimdk_msgs/srv/GetHandType":
            payload = {
                "left_hands_type": getattr(ros_resp, "left_hands_type", 0),
                "right_hands_type": getattr(ros_resp, "right_hands_type", 0),
            }
        # SetMcAction / SetMcInputSource carry no payload beyond the header.
        return _CachedResponse(code=code, msg=msg, payload=payload, trace_id=trace_id)

    # ---- publish ----

    def publish(self, topic: str, msg: dict) -> None:
        with self._lock:
            publisher = self._get_or_create_publisher(topic)
        ros_msg = self._build_publish_msg(topic, msg)
        publisher.publish(ros_msg)

    def _get_or_create_publisher(self, topic: str) -> Any:
        pub = self._publishers.get(topic)
        if pub is not None:
            return pub
        msg_type, qos = _resolve_topic_pub_type(topic)
        pub = self._node.create_publisher(msg_type, topic, qos)
        self._publishers[topic] = pub
        return pub

    def _build_publish_msg(self, topic: str, payload: dict) -> Any:
        """dict -> aimdk_msgs message for a publish topic. DRAFT — confirm
        field names on the unit (docs/real-hardware-setup.md Step 2)."""
        p = payload or {}
        if topic == "/aima/mc/locomotion/velocity":
            from aimdk_msgs.msg import McLocomotionVelocity  # noqa: PLC0415
            m = McLocomotionVelocity()
            m.source = str(p.get("source", ""))
            m.forward_velocity = float(p.get("forward_velocity", 0.0))
            m.lateral_velocity = float(p.get("lateral_velocity", 0.0))
            m.angular_velocity = float(p.get("angular_velocity", 0.0))
            return m
        raise NotImplementedError(
            f"_build_publish_msg for {topic} not yet pinned — see docs/bring-up.md"
        )

    # ---- subscribe / latest ----

    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None:
        msg_type, qos = _resolve_topic_sub_type(topic)

        def _cb(ros_msg: Any) -> None:
            d = _ros_msg_to_dict(ros_msg)
            with self._latest_lock:
                self._latest[topic] = d
            try:
                callback(d)
            except Exception as exc:  # noqa: BLE001
                logger.warning("subscriber for %s raised: %s", topic, exc)

        self._node.create_subscription(msg_type, topic, _cb, qos)

    def latest(self, topic: str) -> Optional[dict]:
        with self._latest_lock:
            snap = self._latest.get(topic)
            return dict(snap) if snap is not None else None

    # ---- lifecycle ----

    def health_check(self) -> bool:
        return self._executor_thread.is_alive()

    def close(self) -> None:
        try:
            self._executor.shutdown()
        except Exception:
            pass
        try:
            self._node.destroy_node()
        except Exception:
            pass
        try:
            self._rclpy.shutdown()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Marshalling helpers — pinned at robot bring-up (Task 28a)
# ---------------------------------------------------------------------------

def _resolve_srv_type(service: str) -> Any:
    """Return the aimdk_msgs service type for a service path.

    DRAFT — basic-controls services wired; confirm the type names import on the
    unit (`ros2 interface show ...`). aimdk_msgs is imported lazily so this
    module stays importable off-robot (only the real transport ever calls it).
    """
    if service == "/aimdk_msgs/srv/SetMcAction":
        from aimdk_msgs.srv import SetMcAction  # noqa: PLC0415
        return SetMcAction
    if service == "/aimdk_msgs/srv/GetMcAction":
        from aimdk_msgs.srv import GetMcAction  # noqa: PLC0415
        return GetMcAction
    if service == "/aimdk_msgs/srv/SetMcInputSource":
        from aimdk_msgs.srv import SetMcInputSource  # noqa: PLC0415
        return SetMcInputSource
    if service == "/aimdk_msgs/srv/GetHandType":
        from aimdk_msgs.srv import GetHandType  # noqa: PLC0415
        return GetHandType
    raise NotImplementedError(
        f"_resolve_srv_type({service}) not yet pinned — see docs/bring-up.md"
    )


def _resolve_topic_pub_type(topic: str) -> tuple:
    """(msg_type, qos) for a publish topic. DRAFT — confirm on the unit."""
    if topic == "/aima/mc/locomotion/velocity":
        from aimdk_msgs.msg import McLocomotionVelocity  # noqa: PLC0415
        from rclpy.qos import QoSProfile  # noqa: PLC0415
        # High-rate command stream; depth-10 is a safe default. Switch to
        # BEST_EFFORT if the controller subscribes best-effort.
        return McLocomotionVelocity, QoSProfile(depth=10)
    raise NotImplementedError(
        f"_resolve_topic_pub_type({topic}) not yet pinned — see docs/bring-up.md"
    )


def _resolve_topic_sub_type(topic: str) -> tuple:
    """(msg_type, qos) for a subscribed topic. DRAFT — confirm on the unit.

    Note: PmuState fields likely differ from the node's normalized keys
    (battery_pct/voltage/current/temp/charging). _ros_msg_to_dict returns the
    raw fields; map them to those keys here or in X2StateCache once confirmed.
    """
    if topic == "/aima/hal/pmu/state":
        from aimdk_msgs.msg import PmuState  # noqa: PLC0415
        from rclpy.qos import QoSProfile  # noqa: PLC0415
        return PmuState, QoSProfile(depth=10)
    raise NotImplementedError(
        f"_resolve_topic_sub_type({topic}) not yet pinned — see docs/bring-up.md"
    )


def _ros_msg_to_dict(msg: Any) -> Dict[str, Any]:
    """Best-effort conversion of an aimdk_msgs message to a dict."""
    if hasattr(msg, "get_fields_and_field_types"):
        return {f: getattr(msg, f) for f in msg.get_fields_and_field_types().keys()}
    return {}
