"""client/types.py — pure dataclasses & enums, no ROS dependency."""
from agibot_x2_node.client.types import (
    X2Mode,
    HandType,
    X2Config,
    X2State,
    X2ErrorCode,
)


def test_x2_mode_enum_has_five_modes():
    assert {m.value for m in X2Mode} == {
        "PASSIVE_DEFAULT",
        "DAMPING_DEFAULT",
        "JOINT_DEFAULT",
        "STAND_DEFAULT",
        "LOCOMOTION_DEFAULT",
    }


def test_hand_type_enum_values():
    assert HandType.DEXTEROUS.value == "dexterous"
    assert HandType.GRIPPER.value == "gripper"
    assert HandType.NONE.value == "none"
    assert HandType.ERROR.value == "error"


def test_x2_config_defaults():
    cfg = X2Config()
    assert cfg.input_source_name == "arp-x2-bridge"
    assert cfg.input_source_priority == 50
    assert cfg.input_source_timeout_ms == 2000
    assert cfg.heartbeat_timeout_ms == 1000
    assert cfg.state_poll_hz == 1.0


def test_x2_state_default():
    s = X2State()
    assert s.action == X2Mode.PASSIVE_DEFAULT
    assert s.hand_type_left == HandType.NONE
    assert s.hand_type_right == HandType.NONE


def test_error_code_set_includes_x2_extensions():
    expected = {
        "WATCHDOG_TRIPPED",
        "INPUT_SOURCE_NOT_REGISTERED",
        "INPUT_SOURCE_EVICTED",
        "HARDWARE_ABSENT",
        "BELOW_START_THRESHOLD",
        "NOT_IMPLEMENTED_IN_1_0",
    }
    actual = {c.value for c in X2ErrorCode}
    assert expected.issubset(actual)
