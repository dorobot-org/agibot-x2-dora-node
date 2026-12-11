"""Mode-C invariant: importing client/* must not transitively import dora/rclpy."""

import importlib
import sys


def test_client_modules_do_not_import_dora_or_rclpy():
    for blocked in ("dora", "rclpy", "rclpy.executors"):
        sys.modules.pop(blocked, None)
    importlib.import_module("agibot_x2_node.client.rclpy")
    importlib.import_module("agibot_x2_node.client.state")
    importlib.import_module("agibot_x2_node.client.types")
    importlib.import_module("agibot_x2_node._offline_rclpy")
    assert "dora" not in sys.modules
    assert "rclpy" not in sys.modules
