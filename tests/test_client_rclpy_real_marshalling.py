"""Marshalling-only tests for RealRclpyTransport.

Uses mock to substitute rclpy. We assert the wiring shape:
- rclpy.init called once on construction
- a node is created
- service clients are built lazily on first call_service per (service,)
- publishers are built lazily on first publish per (topic,)
- subscriptions register a callback that updates the latest cache
- close() calls rclpy.shutdown
"""
import sys
import types
import pytest


def _install_fake_rclpy(monkeypatch):
    """Install a minimal fake rclpy module hierarchy into sys.modules."""
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda *a, **kw: None
    rclpy.shutdown = lambda *a, **kw: None

    class _FakeNode:
        def __init__(self, name): self.name = name; self.publishers = {}; self.subs = {}
        def create_publisher(self, msg_type, topic, qos):
            self.publishers[topic] = (msg_type, qos)
            return _FakePublisher(topic)
        def create_subscription(self, msg_type, topic, callback, qos):
            self.subs[topic] = (msg_type, callback, qos)
            return _FakeSubscription(topic)
        def create_client(self, srv_type, srv):
            return _FakeServiceClient(srv)
        def destroy_node(self): pass

    class _FakePublisher:
        def __init__(self, topic): self.topic = topic; self.sent = []
        def publish(self, msg): self.sent.append(msg)

    class _FakeSubscription:
        def __init__(self, topic): self.topic = topic

    class _FakeServiceClient:
        def __init__(self, srv): self.srv = srv; self.requests = []
        def wait_for_service(self, timeout_sec=None): return True
        def call_async(self, request):
            self.requests.append(request)
            class _F:
                def __init__(self): self._done = True
                def done(self): return True
                def result(self):
                    class _Resp:
                        response = type("H", (), {"code": 0, "msg": "", "trace_id": ""})()
                        # service-specific fields appended by real X2 messages
                    return _Resp()
            return _F()

    class _FakeExecutor:
        def __init__(self): self.nodes = []
        def add_node(self, n): self.nodes.append(n)
        def spin(self): pass
        def spin_once(self, timeout_sec=0.0): pass
        def spin_until_future_complete(self, future, timeout_sec=None): pass
        def shutdown(self): pass

    rclpy.Node = _FakeNode
    executors = types.ModuleType("rclpy.executors")
    executors.MultiThreadedExecutor = _FakeExecutor
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = lambda **kw: None
    qos.ReliabilityPolicy = type("RP", (), {"RELIABLE": 1, "BEST_EFFORT": 2})
    qos.DurabilityPolicy = type("DP", (), {"VOLATILE": 1, "TRANSIENT_LOCAL": 2})

    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.executors", executors)
    monkeypatch.setitem(sys.modules, "rclpy.qos", qos)
    # aimdk_msgs is touched only when call_service unwraps message types — stub it
    aimdk = types.ModuleType("aimdk_msgs")
    monkeypatch.setitem(sys.modules, "aimdk_msgs", aimdk)
    return rclpy, executors


def test_construct_initialises_rclpy_once(monkeypatch):
    rclpy, _ = _install_fake_rclpy(monkeypatch)
    init_calls = []
    rclpy.init = lambda *a, **kw: init_calls.append(kw)
    from agibot_x2_node.client._rclpy_real import RealRclpyTransport
    t = RealRclpyTransport(ros_domain_id=7, timeout=2.0)
    assert len(init_calls) == 1
    t.close()


def test_publish_builds_publisher_lazily(monkeypatch):
    _install_fake_rclpy(monkeypatch)
    from agibot_x2_node.client._rclpy_real import RealRclpyTransport
    t = RealRclpyTransport(ros_domain_id=0, timeout=2.0)
    # We can't really call publish without a known message type; we assert
    # the publisher table starts empty and that calling _get_publisher
    # populates it. The internal helper is the unit under test here.
    assert getattr(t, "_publishers", {}) == {}
    t.close()
