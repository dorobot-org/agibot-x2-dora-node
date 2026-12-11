"""Physics and AimDK-transport tests for MujocoX2Transport against official X2 MJCF."""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import pyarrow as pa
import pytest

from agibot_x2_node.client.mujoco_sim import MujocoX2Transport
from agibot_x2_node.node import AgibotX2Node

SCENE_PATH = os.environ.get("X2_MUJOCO_SCENE", "")
HAS_SCENE = bool(SCENE_PATH) and Path(SCENE_PATH).is_file()
requires_scene = pytest.mark.skipif(not HAS_SCENE, reason="X2_MUJOCO_SCENE not set to a valid MJCF scene.xml")


class _RecordingDoraNode:
    def __init__(self) -> None:
        self.outputs: dict[str, list[dict]] = {}

    def send_output(self, port: str, payload, metadata=None) -> None:
        items = payload.to_pylist() if hasattr(payload, "to_pylist") else list(payload)
        self.outputs.setdefault(port, []).extend(
            json.loads(i) if isinstance(i, str) else i for i in items
        )


def _req(verb: str, params: dict | None = None, *, req_id: str = "r1") -> dict:
    return {
        "type": "INPUT",
        "id": "cmd_request",
        "value": pa.array([
            json.dumps({
                "envelope_version": "1.0",
                "spec_version": "1.0.0",
                "verb": verb,
                "target": "agibot-x2-001",
                "request_id": req_id,
                "ts": "2026-12-10T00:00:00.000Z",
                "auth": {"cmd_token": "tester"},
                "params": params or {},
            })
        ]),
    }


def test_missing_scene_path_fails_fast():
    with pytest.raises((FileNotFoundError, ValueError)):
        MujocoX2Transport("")
    with pytest.raises((FileNotFoundError, ValueError)):
        MujocoX2Transport("/nonexistent/path/to/scene.xml")


@requires_scene
def test_loads_official_x2_scene_and_steps_physics():
    sim = MujocoX2Transport(SCENE_PATH, realtime=False)
    try:
        assert sim.health_check() is True
        assert sim.model.nu == 31
        hand_type = sim.call_service("/aimdk_msgs/srv/GetHandType", {})
        assert hand_type.code == 0
        assert hand_type.payload["left_hands_type"] == 1
        assert hand_type.payload["right_hands_type"] == 1

        time.sleep(0.08)
        action = sim.call_service("/aimdk_msgs/srv/GetMcAction", {})
        assert action.code == 0
        assert action.payload["action_desc"] == "STAND_DEFAULT"
        assert action.payload["sim_step_count"] > 0
        snap = sim.snapshot()
        assert all(math.isfinite(v) for v in snap["joints"].values())
        assert math.isfinite(snap["base_pose"]["z"])
    finally:
        sim.close()


@requires_scene
def test_locomotion_blocked_in_passive_and_moves_in_locomotion_mode():
    sim = MujocoX2Transport(SCENE_PATH, realtime=False)
    try:
        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "PASSIVE_DEFAULT"})
        x0 = sim.snapshot()["base_pose"]["x"]
        sim.publish(
            "/aima/mc/locomotion/velocity",
            {"forward_velocity": 0.35, "lateral_velocity": 0.0, "angular_velocity": 0.2},
        )
        time.sleep(0.1)
        assert abs(sim.snapshot()["base_pose"]["x"] - x0) < 1e-4

        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "LOCOMOTION_DEFAULT"})
        sim.publish(
            "/aima/mc/locomotion/velocity",
            {"forward_velocity": 0.4, "lateral_velocity": 0.0, "angular_velocity": 0.3},
        )
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            snap = sim.snapshot()
            if snap["base_pose"]["x"] > 0.05 and abs(snap["base_pose"]["yaw"]) > 0.02:
                break
            time.sleep(0.02)
        snap = sim.snapshot()
        assert snap["base_pose"]["x"] > 0.05
        assert abs(snap["base_pose"]["yaw"]) > 0.02
        assert all(math.isfinite(v) for v in snap["joints"].values())
    finally:
        sim.close()


@requires_scene
def test_estop_passive_zeroes_velocity_and_stops_base():
    sim = MujocoX2Transport(SCENE_PATH, realtime=False)
    try:
        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "LOCOMOTION_DEFAULT"})
        sim.publish(
            "/aima/mc/locomotion/velocity",
            {"forward_velocity": 0.4, "lateral_velocity": 0.0, "angular_velocity": 0.0},
        )
        time.sleep(0.15)
        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "PASSIVE_DEFAULT"})
        snap_after_stop = sim.snapshot()
        assert snap_after_stop["mode"] == "PASSIVE_DEFAULT"
        assert snap_after_stop["cmd_vel"] == {"forward": 0.0, "lateral": 0.0, "angular": 0.0}
        x_stop = snap_after_stop["base_pose"]["x"]
        time.sleep(0.1)
        assert abs(sim.snapshot()["base_pose"]["x"] - x_stop) < 1e-4
    finally:
        sim.close()


@requires_scene
def test_set_hand_and_get_hand_drive_real_mujoco_joints():
    sim = MujocoX2Transport(SCENE_PATH, realtime=False)
    try:
        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "STAND_DEFAULT"})
        r_set = sim.call_service(
            "/aimdk_msgs/srv/SetAgiHand",
            {
                "side": "left",
                "wrist_pitch": 0.32,
                "wrist_yaw": 0.25,
                "fingers": [0.8, 0.8, 0.8, 0.8, 0.8],
            },
        )
        assert r_set.code == 0
        deadline = time.monotonic() + 2.0
        pitch_val = 0.0
        while time.monotonic() < deadline:
            r_get = sim.call_service("/aimdk_msgs/srv/GetAgiHand", {"side": "left"})
            pitch_val = r_get.payload["joint_qpos"]["left_wrist_pitch_joint"]
            if pitch_val > 0.15:
                break
            time.sleep(0.02)
        assert pitch_val > 0.15
        assert r_get.payload["fingers"] == [0.8, 0.8, 0.8, 0.8, 0.8]
    finally:
        sim.close()


@requires_scene
def test_node_env_wiring_and_aux_services(monkeypatch):
    monkeypatch.setenv("ROBOT_ID", "agibot-x2-001")
    monkeypatch.setenv("X2_MUJOCO_SIM", "1")
    monkeypatch.setenv("X2_MUJOCO_SCENE", SCENE_PATH)
    monkeypatch.delenv("X2_FAKE_ROS", raising=False)
    node = AgibotX2Node()
    dora = _RecordingDoraNode()
    try:
        node.start(dora)
        assert len(dora.outputs["capabilities"]) == 1

        node.on_event(_req("vendor.agibot.x2.bms.get_state", req_id="r-bms"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True
        assert dora.outputs["cmd_response"][-1]["data"]["battery_pct"] > 0

        node.on_event(_req("vendor.agibot.x2.light.set", {"color": "green", "mode": "solid"}, req_id="r-l1"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True
        node.on_event(_req("vendor.agibot.x2.light.get", req_id="r-l2"), dora)
        assert dora.outputs["cmd_response"][-1]["data"]["color"] == "green"

        node.on_event(_req("vendor.agibot.x2.audio.tts", {"text": "hello mujoco"}, req_id="r-a1"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True

        node.on_event(_req("vendor.agibot.x2.motion.set_action", {"action": "LOCOMOTION_DEFAULT"}, req_id="r-m1"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True

        node.on_event(_req("vendor.agibot.x2.motion.planning_move", {"forward_velocity": 0.25}, req_id="r-m2"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True

        node.on_event(_req("robot.estop", {"reason": "test_done"}, req_id="r-es"), dora)
        assert dora.outputs["cmd_response"][-1]["ok"] is True
    finally:
        node.stop()


@requires_scene
def test_non_finite_velocity_and_hand_inputs_rejected_without_crashing_sim():
    """Important #2: NaN/Inf velocity or hand targets must never crash _sim_loop or slam joint limits."""
    sim = MujocoX2Transport(SCENE_PATH, realtime=False)
    try:
        sim.call_service("/aimdk_msgs/srv/SetMcAction", {"action_desc": "LOCOMOTION_DEFAULT"})
        # Inf angular velocity must be rejected/ignored, leaving sim thread alive & finite
        sim.publish(
            "/aima/mc/locomotion/velocity",
            {"forward_velocity": float("nan"), "lateral_velocity": 0.0, "angular_velocity": float("inf")},
        )
        time.sleep(0.08)
        assert sim._thread.is_alive()
        snap = sim.snapshot()
        assert math.isfinite(snap["base_pose"]["yaw"])
        assert math.isfinite(snap["base_pose"]["x"])

        # NaN in SetAgiHand must return code=400 and NOT slam wrist_pitch to its upper limit
        r_bad = sim.call_service(
            "/aimdk_msgs/srv/SetAgiHand",
            {"side": "left", "wrist_pitch": float("nan"), "fingers": [float("nan")]},
        )
        assert r_bad.code == 400
        assert sim._targets["left_wrist_pitch_joint"] == 0.0
    finally:
        sim.close()
