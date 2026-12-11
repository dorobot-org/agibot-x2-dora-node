# X2 bring-up smoke checklist

Fill in once a real X2 dev compute unit is reachable. The unit tests run
fully offline via `_offline_rclpy`; the marshalling in `client/_rclpy_real.py`
(`_resolve_srv_type`, `_resolve_topic_pub_type`, `_resolve_topic_sub_type`,
`_build_request`, `_parse_response`, `_build_publish_msg`) is pinned here
against the live `aimdk_msgs` types before real-hardware deployment.

For each branch in `client/_rclpy_real.py`, capture:
- the aimdk_msgs service / message type name + import path,
- one round-trip request/response (`ros2 service call …`),
- a smoke result from running the dora node against it.

Branches to fill in:
- /aimdk_msgs/srv/GetMcAction
- /aimdk_msgs/srv/SetMcAction
- /aimdk_msgs/srv/SetMcInputSource
- /aimdk_msgs/srv/GetCurrentInputSource
- /aimdk_msgs/srv/GetHandType
- /aimdk_msgs/srv/SetAgiHand (and Get)
- /aimdk_msgs/srv/SetGripper (and Get)
- /aimdk_msgs/srv/SetLedStrip (and Get)
- /aimdk_msgs/srv/PlayTts
- /aimdk_msgs/srv/StopAudio
- /aima/mc/locomotion/velocity (publish: McLocomotionVelocity)
- /aima/hal/pmu/state (subscribe)
