"""Pure-Python data types for AgiBot X2 AimDK v0.9.0.

Mode enum, hand-type enum, X2-specific error codes, X2Config dataclass.
No ROS imports — safe to import in test environments without rclpy.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass
from typing import Optional


class X2Mode(str, enum.Enum):
    """AimDK_X2 motion modes (Interface §5.1.1)."""
    PASSIVE_DEFAULT = "PASSIVE_DEFAULT"
    DAMPING_DEFAULT = "DAMPING_DEFAULT"
    JOINT_DEFAULT = "JOINT_DEFAULT"
    STAND_DEFAULT = "STAND_DEFAULT"
    LOCOMOTION_DEFAULT = "LOCOMOTION_DEFAULT"


class HandType(str, enum.Enum):
    DEXTEROUS = "dexterous"
    GRIPPER = "gripper"
    NONE = "none"
    ERROR = "error"


class X2ErrorCode(str, enum.Enum):
    """Vendor-extension error codes. Common codes from SPEC-VENDOR-NODE-V1 §9
    are reused unchanged; these are X2 additions."""
    WATCHDOG_TRIPPED = "WATCHDOG_TRIPPED"
    INPUT_SOURCE_NOT_REGISTERED = "INPUT_SOURCE_NOT_REGISTERED"
    INPUT_SOURCE_EVICTED = "INPUT_SOURCE_EVICTED"
    HARDWARE_ABSENT = "HARDWARE_ABSENT"
    BELOW_START_THRESHOLD = "BELOW_START_THRESHOLD"
    NOT_IMPLEMENTED_IN_1_0 = "NOT_IMPLEMENTED_IN_1_0"


@dataclass(frozen=True)
class X2Config:
    input_source_name: str = "arp-x2-bridge"
    input_source_priority: int = 50         # vendor recommends 20–100
    input_source_timeout_ms: int = 2000     # MC arbitration timeout
    heartbeat_timeout_ms: int = 1000        # 0 disables (forfeits v1 conformance)
    state_poll_hz: float = 1.0
    ros_service_timeout_s: float = 5.0


@dataclass
class X2State:
    """Latest cached robot state — populated by X2StateCache."""
    action: X2Mode = X2Mode.PASSIVE_DEFAULT
    action_desc: str = ""
    action_status: str = "unknown"        # "running" | "switching" | "unknown"
    hand_type_left: HandType = HandType.NONE
    hand_type_right: HandType = HandType.NONE
    battery_pct: Optional[float] = None
    voltage: Optional[float] = None
    current: Optional[float] = None
    temp: Optional[float] = None
    charging: bool = False
    trace_id: Optional[str] = None
