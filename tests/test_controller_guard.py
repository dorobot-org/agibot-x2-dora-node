"""ControllerGuard rejects start if the X2 ROS graph is unreachable."""

import pytest

from agibot_x2_node._offline_rclpy import FakeRclpyClient
from agibot_x2_node.client.rclpy import AgibotX2Client
from agibot_x2_node.controller_guard import (
    AgibotX2ControllerGuard,
    ControllerGuardError,
)


def test_guard_passes_when_health_check_true():
    client = AgibotX2Client(transport=FakeRclpyClient())
    AgibotX2ControllerGuard(client).check()  # must not raise


def test_guard_fails_when_health_check_false():
    fake = FakeRclpyClient()
    # Force health_check to return False
    fake.health_check = lambda: False  # type: ignore[assignment]
    client = AgibotX2Client(transport=fake)
    with pytest.raises(ControllerGuardError) as exc:
        AgibotX2ControllerGuard(client).check()
    assert "X2" in str(exc.value)
