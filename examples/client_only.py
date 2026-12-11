"""Mode C: drive an X2 directly via AgibotX2Client (no dora).

Default: uses FakeRclpyClient via X2_FAKE_ROS=1. Set X2_FAKE_ROS=0 (or unset
to the real path) to exercise the real rclpy transport — requires rclpy +
aimdk_msgs on the host and a reachable X2 ROS 2 graph.

    X2_FAKE_ROS=1 python examples/client_only.py
"""
import os

from agibot_x2_node.client import AgibotX2Client, X2Mode


def main() -> None:
    if os.environ.get("X2_FAKE_ROS", "1") == "1":
        from agibot_x2_node._offline_rclpy import FakeRclpyClient
        transport = FakeRclpyClient()
    else:
        transport = None  # AgibotX2Client builds the real rclpy transport lazily
    client = AgibotX2Client(transport=transport)
    print("GetMcAction:", client.call_service("/aimdk_msgs/srv/GetMcAction", {}).payload)
    print("Setting STAND_DEFAULT...")
    client.call_service(
        "/aimdk_msgs/srv/SetMcAction",
        {"action_desc": X2Mode.STAND_DEFAULT.value, "source": "arp-x2-bridge"},
    )
    client.close()


if __name__ == "__main__":
    main()
