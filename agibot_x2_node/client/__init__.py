"""Mode-C importable client surface.

Apps that don't need a dora dataflow can:
    from agibot_x2_node.client import AgibotX2Client
    client = AgibotX2Client()
    client.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "STAND_DEFAULT"})
"""

from agibot_x2_node.client.rclpy import (
    AgibotX2Client,
    AgibotX2Error,
    AgibotX2ServiceError,
    AgibotX2Response,
)
from agibot_x2_node.client.state import X2StateCache
from agibot_x2_node.client.types import (
    HandType,
    X2Config,
    X2ErrorCode,
    X2Mode,
    X2State,
)

__all__ = [
    "AgibotX2Client",
    "AgibotX2Error",
    "AgibotX2ServiceError",
    "AgibotX2Response",
    "X2StateCache",
    "X2Config",
    "X2State",
    "X2Mode",
    "HandType",
    "X2ErrorCode",
]
