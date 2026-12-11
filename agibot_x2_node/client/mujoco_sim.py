"""MuJoCo physics transport for AgiBot X2 (official AgibotTech/agibot_x2_urdf MJCF).

Implements the exact `_Transport` protocol consumed by `AgibotX2Client`
(`call_service`, `publish`, `subscribe`, `latest`, `health_check`, `close`).
Activated in `AgibotX2Node` when `X2_MUJOCO_SIM=1` and `X2_MUJOCO_SCENE` points
to an X2 MJCF scene file (e.g. `X2_URDF-v1.4.0/scene.xml`).

Mode-C safety: does not import `dora` or `rclpy`; `mujoco` is lazy-imported
inside `__init__`.
"""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional

from agibot_x2_node._offline_rclpy import FakeRclpyResponse
from agibot_x2_node.client.types import X2Mode

_HAND_JOINT_KEYS: dict[str, tuple[tuple[str, str], ...]] = {
    "left": (
        ("wrist_yaw", "left_wrist_yaw_joint"),
        ("wrist_pitch", "left_wrist_pitch_joint"),
        ("wrist_roll", "left_wrist_roll_joint"),
        ("elbow", "left_elbow_joint"),
        ("shoulder_pitch", "left_shoulder_pitch_joint"),
        ("shoulder_roll", "left_shoulder_roll_joint"),
        ("shoulder_yaw", "left_shoulder_yaw_joint"),
    ),
    "right": (
        ("wrist_yaw", "right_wrist_yaw_joint"),
        ("wrist_pitch", "right_wrist_pitch_joint"),
        ("wrist_roll", "right_wrist_roll_joint"),
        ("elbow", "right_elbow_joint"),
        ("shoulder_pitch", "right_shoulder_pitch_joint"),
        ("shoulder_roll", "right_shoulder_roll_joint"),
        ("shoulder_yaw", "right_shoulder_yaw_joint"),
    ),
}


class MujocoX2Transport:
    """In-process MuJoCo simulation transport matching AgiBot X2 AimDK v0.9.0."""

    def __init__(
        self,
        scene_path: str | Path,
        *,
        viewer: bool = False,
        realtime: bool = True,
    ) -> None:
        raw = str(scene_path).strip() if scene_path is not None else ""
        if not raw:
            raise ValueError("X2_MUJOCO_SCENE must be set to a valid MuJoCo scene.xml path")
        path = Path(raw)
        if not path.is_file():
            raise FileNotFoundError(f"MuJoCo scene file not found: {path}")

        import mujoco  # noqa: PLC0415

        self._mj = mujoco
        self._scene_path = path
        self._realtime = bool(realtime)
        self._use_viewer = bool(viewer)
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._closed = False
        self._viewer = None

        # Map joint name -> (qpos_adr, dof_adr, range_lo, range_hi)
        self._joints: dict[str, tuple[int, int, float, float]] = {}
        for jid in range(self.model.njnt):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            if not name or self.model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            qadr = int(self.model.jnt_qposadr[jid])
            dadr = int(self.model.jnt_dofadr[jid])
            lo, hi = float(self.model.jnt_range[jid][0]), float(self.model.jnt_range[jid][1])
            self._joints[name] = (qadr, dadr, lo, hi)

        # Per-actuator metadata: (actuator_idx, joint_name, qpos_adr, dof_adr, kp, kd, ctrl_lo, ctrl_hi)
        self._actuators: list[tuple[int, str, int, int, float, float, float, float]] = []
        for aid in range(self.model.nu):
            jid = int(self.model.actuator_trnid[aid][0])
            jname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
            qadr = int(self.model.jnt_qposadr[jid])
            dadr = int(self.model.jnt_dofadr[jid])
            lo, hi = float(self.model.actuator_ctrlrange[aid][0]), float(self.model.actuator_ctrlrange[aid][1])
            u_max = max(abs(lo), abs(hi), 1.0)
            kp = min(max(u_max * 2.5, 4.0), 120.0)
            kd = min(max(u_max * 0.18, 0.3), 10.0)
            self._actuators.append((aid, jname, qadr, dadr, kp, kd, lo, hi))

        # Initial upright root pose and nominal joint targets
        self._has_free_root = (
            self.model.njnt > 0 and self.model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE
        )
        self._base_x = float(self.data.qpos[0]) if self._has_free_root else 0.0
        self._base_y = float(self.data.qpos[1]) if self._has_free_root else 0.0
        self._base_z = float(self.data.qpos[2]) if self._has_free_root else 0.68
        self._base_yaw = 0.0
        self._targets: dict[str, float] = {jname: 0.0 for jname in self._joints}

        # Robot high-level state
        self._mode: X2Mode = X2Mode.STAND_DEFAULT
        self._cmd_vel: dict[str, float] = {"forward": 0.0, "lateral": 0.0, "angular": 0.0}
        self._gait_phase = 0.0
        self._step_count = 0
        self._input_source: Optional[dict[str, Any]] = None
        self._hand_fingers: dict[str, list[float]] = {
            "left": [0.0, 0.0, 0.0, 0.0, 0.0],
            "right": [0.0, 0.0, 0.0, 0.0, 0.0],
        }
        self._gripper_pos: dict[str, float] = {"left": 0.0, "right": 0.0}
        self._led_state: dict[str, Any] = {"color": "blue", "mode": "solid", "brightness": 1.0}
        self._last_tts: dict[str, Any] = {"text": "", "playing": False}
        self._subscriptions: dict[str, Callable[[dict], None]] = {}
        self._pmu: dict[str, Any] = {
            "battery_pct": 94.0,
            "voltage": 51.2,
            "current": -2.4,
            "temp": 31.5,
            "charging": False,
        }

        if self._use_viewer:
            import mujoco.viewer  # noqa: PLC0415
            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)

        self._thread = threading.Thread(
            target=self._sim_loop,
            name="agibot-x2-mujoco-sim",
            daemon=True,
        )
        self._thread.start()

    # ---- physics thread ----

    def _sim_loop(self) -> None:
        dt = float(self.model.opt.timestep)
        substeps = max(1, int(round(0.005 / dt)))  # 5 ms control tick
        tick_wall = substeps * dt
        while not self._stop_evt.is_set():
            t0 = time.monotonic()
            with self._lock:
                self._step_batch_locked(substeps, dt)
                if self._viewer is not None and self._viewer.is_running():
                    self._viewer.sync()
            if self._realtime:
                rem = tick_wall - (time.monotonic() - t0)
                if rem > 0:
                    self._stop_evt.wait(rem)
            else:
                # Yield briefly so callers acquiring the lock never starve
                time.sleep(0.001)

    def _step_batch_locked(self, substeps: int, dt: float) -> None:
        mode = self._mode
        vx = self._cmd_vel["forward"]
        vy = self._cmd_vel["lateral"]
        wz = self._cmd_vel["angular"]

        gait_offsets: dict[str, float] = {}
        if mode == X2Mode.LOCOMOTION_DEFAULT:
            batch_dt = substeps * dt
            speed = math.hypot(vx, vy) + abs(wz)
            if speed > 1e-4:
                cy, sy = math.cos(self._base_yaw), math.sin(self._base_yaw)
                self._base_x += (cy * vx - sy * vy) * batch_dt
                self._base_y += (sy * vx + cy * vy) * batch_dt
                self._base_yaw += wz * batch_dt
                self._gait_phase += batch_dt * (4.0 + 3.0 * min(speed, 1.5))
                amp = min(0.28, 0.25 * speed)
                s = math.sin(self._gait_phase)
                gait_offsets = {
                    "left_hip_pitch_joint": amp * s,
                    "right_hip_pitch_joint": -amp * s,
                    "left_knee_joint": max(0.0, amp * 1.4 * (-s)) + 0.08,
                    "right_knee_joint": max(0.0, amp * 1.4 * s) + 0.08,
                    "left_ankle_pitch_joint": -0.3 * amp * s,
                    "right_ankle_pitch_joint": 0.3 * amp * s,
                }

        for _ in range(substeps):
            if mode == X2Mode.PASSIVE_DEFAULT:
                self.data.ctrl[:] = 0.0
            elif mode == X2Mode.DAMPING_DEFAULT:
                for aid, _jname, _qadr, dadr, _kp, kd, lo, hi in self._actuators:
                    tau = -kd * float(self.data.qvel[dadr])
                    self.data.ctrl[aid] = max(lo, min(hi, tau))
            else:
                for aid, jname, qadr, dadr, kp, kd, lo, hi in self._actuators:
                    q_des = self._targets.get(jname, 0.0) + gait_offsets.get(jname, 0.0)
                    q_cur = float(self.data.qpos[qadr])
                    qd_cur = float(self.data.qvel[dadr])
                    tau = kp * (q_des - q_cur) - kd * qd_cur
                    self.data.ctrl[aid] = max(lo, min(hi, tau))

            if self._has_free_root:
                self._pin_root_locked()
            self._mj.mj_step(self.model, self.data)
            if self._has_free_root:
                self._pin_root_locked()
            self._step_count += 1

        # Gentle battery telemetry update
        drain = 0.0001 if mode in (X2Mode.LOCOMOTION_DEFAULT, X2Mode.STAND_DEFAULT) else 0.00002
        self._pmu["battery_pct"] = max(5.0, round(self._pmu["battery_pct"] - drain, 4))

    def _pin_root_locked(self) -> None:
        half = 0.5 * self._base_yaw
        self.data.qpos[0] = self._base_x
        self.data.qpos[1] = self._base_y
        self.data.qpos[2] = self._base_z
        self.data.qpos[3] = math.cos(half)
        self.data.qpos[4] = 0.0
        self.data.qpos[5] = 0.0
        self.data.qpos[6] = math.sin(half)
        self.data.qvel[0:6] = 0.0

    def _clamp_target(self, jname: str, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError(f"non-finite target for {jname}: {value!r}")
        lo, hi = self._joints[jname][2], self._joints[jname][3]
        if lo < hi:
            return max(lo, min(hi, value))
        return value

    @staticmethod
    def _finite_float(value: Any, name: str) -> float:
        if isinstance(value, bool):
            raise ValueError(f"{name} must be a finite number")
        f = float(value)
        if not math.isfinite(f):
            raise ValueError(f"{name} must be finite, got {value!r}")
        return f

    # ---- public telemetry snapshot ----

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            joints = {
                name: round(float(self.data.qpos[qadr]), 5)
                for name, (qadr, _dadr, _lo, _hi) in self._joints.items()
            }
            return {
                "step_count": self._step_count,
                "sim_time_s": round(float(self.data.time), 4),
                "mode": self._mode.value,
                "base_pose": {
                    "x": round(self._base_x, 5),
                    "y": round(self._base_y, 5),
                    "z": round(self._base_z, 5),
                    "yaw": round(self._base_yaw, 5),
                },
                "cmd_vel": dict(self._cmd_vel),
                "joints": joints,
                "hand_state": {
                    "left": list(self._hand_fingers["left"]),
                    "right": list(self._hand_fingers["right"]),
                },
            }

    # ---- _Transport protocol ----

    def call_service(self, service: str, request: dict, *, timeout: float = 5.0) -> FakeRclpyResponse:
        del timeout
        req = dict(request or {})
        with self._lock:
            if service == "/aimdk_msgs/srv/GetHandType":
                return FakeRclpyResponse(
                    code=0,
                    msg="",
                    payload={"left_hands_type": 0x01, "right_hands_type": 0x01},
                )
            if service == "/aimdk_msgs/srv/SetMcInputSource":
                action = req.get("action")
                if action == "ADD":
                    self._input_source = dict(req.get("input_source") or {})
                elif action == "DELETE":
                    self._input_source = None
                return FakeRclpyResponse(code=0, msg="", payload={"ok": True})
            if service == "/aimdk_msgs/srv/SetMcAction":
                action_desc = str(req.get("action_desc", ""))
                try:
                    new_mode = X2Mode(action_desc)
                except ValueError:
                    return FakeRclpyResponse(code=400, msg=f"unknown X2Mode {action_desc!r}", payload={})
                self._mode = new_mode
                if new_mode != X2Mode.LOCOMOTION_DEFAULT:
                    self._cmd_vel = {"forward": 0.0, "lateral": 0.0, "angular": 0.0}
                return FakeRclpyResponse(code=0, msg="", payload={"action_desc": new_mode.value})
            if service == "/aimdk_msgs/srv/GetMcAction":
                return FakeRclpyResponse(
                    code=0,
                    msg="",
                    payload={
                        "action_desc": self._mode.value,
                        "action_status": "running",
                        "sim_step_count": self._step_count,
                        "sim_base_pose": {
                            "x": round(self._base_x, 5),
                            "y": round(self._base_y, 5),
                            "z": round(self._base_z, 5),
                            "yaw": round(self._base_yaw, 5),
                        },
                    },
                )
            if service == "/aimdk_msgs/srv/SetAgiHand":
                side = str(req.get("side", "left"))
                if side not in ("left", "right"):
                    return FakeRclpyResponse(code=400, msg=f"invalid side {side!r}", payload={})
                try:
                    new_fingers = None
                    if isinstance(req.get("fingers"), list):
                        new_fingers = [self._finite_float(v, "fingers") for v in req["fingers"]]
                    new_targets: dict[str, float] = {}
                    for field_key, jname in _HAND_JOINT_KEYS[side]:
                        if field_key in req and jname in self._joints:
                            new_targets[jname] = self._clamp_target(jname, self._finite_float(req[field_key], field_key))
                    if isinstance(req.get("joints"), dict):
                        for jname, val in req["joints"].items():
                            if jname in self._joints:
                                new_targets[jname] = self._clamp_target(jname, self._finite_float(val, jname))
                except (TypeError, ValueError) as exc:
                    return FakeRclpyResponse(code=400, msg=str(exc), payload={})
                if new_fingers is not None:
                    self._hand_fingers[side] = new_fingers
                self._targets.update(new_targets)
                return FakeRclpyResponse(code=0, msg="", payload={"applied": True, "side": side})
            if service == "/aimdk_msgs/srv/GetAgiHand":
                side = str(req.get("side", "left"))
                if side not in ("left", "right"):
                    return FakeRclpyResponse(code=400, msg=f"invalid side {side!r}", payload={})
                joint_qpos = {
                    jname: round(float(self.data.qpos[self._joints[jname][0]]), 5)
                    for _k, jname in _HAND_JOINT_KEYS[side]
                    if jname in self._joints
                }
                return FakeRclpyResponse(
                    code=0,
                    msg="",
                    payload={
                        "side": side,
                        "fingers": list(self._hand_fingers[side]),
                        "joint_qpos": joint_qpos,
                    },
                )
            if service == "/aimdk_msgs/srv/SetGripper":
                side = str(req.get("side", "left"))
                if side not in ("left", "right"):
                    return FakeRclpyResponse(code=400, msg=f"invalid side {side!r}", payload={})
                if "position" in req:
                    try:
                        self._gripper_pos[side] = self._finite_float(req["position"], "position")
                    except (TypeError, ValueError) as exc:
                        return FakeRclpyResponse(code=400, msg=str(exc), payload={})
                return FakeRclpyResponse(code=0, msg="", payload={"applied": True, "side": side})
            if service == "/aimdk_msgs/srv/GetGripper":
                side = str(req.get("side", "left"))
                if side not in ("left", "right"):
                    return FakeRclpyResponse(code=400, msg=f"invalid side {side!r}", payload={})
                return FakeRclpyResponse(
                    code=0,
                    msg="",
                    payload={"side": side, "position": self._gripper_pos[side]},
                )
            if service == "/aimdk_msgs/srv/SetLedStrip":
                self._led_state.update(req)
                return FakeRclpyResponse(code=0, msg="", payload=dict(self._led_state))
            if service == "/aimdk_msgs/srv/GetLedStrip":
                return FakeRclpyResponse(code=0, msg="", payload=dict(self._led_state))
            if service == "/aimdk_msgs/srv/PlayTts":
                try:
                    vol = self._finite_float(req.get("volume", 1.0), "volume")
                except (TypeError, ValueError) as exc:
                    return FakeRclpyResponse(code=400, msg=str(exc), payload={})
                self._last_tts = {
                    "text": str(req.get("text", "")),
                    "voice": str(req.get("voice", "")),
                    "volume": vol,
                    "playing": True,
                }
                return FakeRclpyResponse(code=0, msg="", payload=dict(self._last_tts))
            if service == "/aimdk_msgs/srv/StopAudio":
                self._last_tts["playing"] = False
                return FakeRclpyResponse(code=0, msg="", payload={"playing": False})
            return FakeRclpyResponse(code=0, msg="", payload={})

    def publish(self, topic: str, msg: dict) -> None:
        payload = dict(msg or {})
        with self._lock:
            if topic == "/aima/mc/locomotion/velocity":
                if self._mode == X2Mode.LOCOMOTION_DEFAULT:
                    try:
                        fwd = self._finite_float(payload.get("forward_velocity", 0.0), "forward_velocity")
                        lat = self._finite_float(payload.get("lateral_velocity", 0.0), "lateral_velocity")
                        ang = self._finite_float(payload.get("angular_velocity", 0.0), "angular_velocity")
                        self._cmd_vel = {"forward": fwd, "lateral": lat, "angular": ang}
                    except (TypeError, ValueError):
                        self._cmd_vel = {"forward": 0.0, "lateral": 0.0, "angular": 0.0}
                else:
                    self._cmd_vel = {"forward": 0.0, "lateral": 0.0, "angular": 0.0}
        cb = self._subscriptions.get(topic)
        if cb is not None:
            cb(payload)

    def subscribe(self, topic: str, callback: Callable[[dict], None]) -> None:
        self._subscriptions[topic] = callback

    def latest(self, topic: str) -> Optional[dict]:
        with self._lock:
            if topic == "/aima/hal/pmu/state":
                return dict(self._pmu)
            return None

    def health_check(self) -> bool:
        return not self._closed

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._stop_evt.set()
        self._thread.join(timeout=2.0)
        if self._viewer is not None:
            try:
                self._viewer.close()
            except Exception:  # noqa: BLE001
                pass
            self._viewer = None
