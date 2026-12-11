"""Startup precondition: refuse to start AgibotX2Node if the X2 ROS
graph is unreachable from the dev compute unit. Mirrors A2's
AgibotControllerGuard."""

from __future__ import annotations

import logging

from agibot_x2_node.client.rclpy import AgibotX2Client

logger = logging.getLogger(__name__)


class ControllerGuardError(RuntimeError):
    pass


class AgibotX2ControllerGuard:
    def __init__(self, client: AgibotX2Client) -> None:
        self._client = client

    def check(self) -> None:
        if not self._client.health_check():
            raise ControllerGuardError(
                "X2 ROS graph not reachable from dev compute unit. "
                "Confirm rclpy is initialised and the AimDK aimdk_msgs "
                "services are running on PC1."
            )
