"""X2StateCache — assembles X2State from rclpy service call + cached
topic latest. Data-only; the 1 Hz worker lives in AgibotX2Node."""

from __future__ import annotations

import logging
from typing import Optional

from agibot_x2_node.client.rclpy import (
    AgibotX2Client,
    AgibotX2Error,
    AgibotX2ServiceError,
)
from agibot_x2_node.client.types import HandType, X2Mode, X2State

logger = logging.getLogger(__name__)

PMU_TOPIC = "/aima/hal/pmu/state"
GET_MC_ACTION_SRV = "/aimdk_msgs/srv/GetMcAction"


class X2StateCache:
    def __init__(
        self,
        *,
        client: AgibotX2Client,
        hand_left: HandType = HandType.NONE,
        hand_right: HandType = HandType.NONE,
        failures_to_unhealthy: int = 5,
    ) -> None:
        self._client = client
        self._hand_left = hand_left
        self._hand_right = hand_right
        self._last_state = X2State(
            hand_type_left=hand_left, hand_type_right=hand_right,
        )
        self.consecutive_failures = 0
        self._failures_to_unhealthy = failures_to_unhealthy

    def update_hand_types(self, left: HandType, right: HandType) -> None:
        self._hand_left = left
        self._hand_right = right
        self._last_state.hand_type_left = left
        self._last_state.hand_type_right = right

    def poll_once(self) -> X2State:
        """Refresh and return the latest snapshot. Never raises."""
        action = self._last_state.action
        action_desc = self._last_state.action_desc
        action_status = self._last_state.action_status
        try:
            resp = self._client.call_service(GET_MC_ACTION_SRV, {})
            try:
                action_desc = str(resp.payload.get("action_desc", action_desc))
                action = X2Mode(action_desc) if action_desc in X2Mode.__members__ else action
            except ValueError:
                pass
            action_status = str(resp.payload.get("action_status", action_status))
            self.consecutive_failures = 0
        except (AgibotX2Error, AgibotX2ServiceError) as exc:
            self.consecutive_failures += 1
            logger.warning(
                "X2StateCache: GetMcAction failed (%d/%d): %s",
                self.consecutive_failures, self._failures_to_unhealthy, exc,
            )

        pmu = self._client.latest(PMU_TOPIC) or {}
        state = X2State(
            action=action,
            action_desc=action_desc,
            action_status=action_status,
            hand_type_left=self._hand_left,
            hand_type_right=self._hand_right,
            battery_pct=pmu.get("battery_pct"),
            voltage=pmu.get("voltage"),
            current=pmu.get("current"),
            temp=pmu.get("temp"),
            charging=bool(pmu.get("charging", False)),
        )
        self._last_state = state
        return state

    def is_healthy(self) -> bool:
        return self.consecutive_failures < self._failures_to_unhealthy

    def reset_health(self) -> None:
        self.consecutive_failures = 0
