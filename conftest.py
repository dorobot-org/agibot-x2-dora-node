"""Pytest configuration — keeps rclpy out of unit-test imports.

The `_offline_rclpy` shim lives at agibot_x2_node._offline_rclpy and is
imported by tests instead of `rclpy`. This conftest sets X2_FAKE_ROS=1 so
the runtime entry point (node.main) also picks up the offline path when
tests instantiate AgibotX2Node directly.
"""
import os

os.environ.setdefault("X2_FAKE_ROS", "1")
os.environ.setdefault("ROBOT_ID", "test-x2-001")
