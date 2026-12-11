"""AgibotX2Node — dora-rs vendor adapter for AgiBot X2 humanoid.

Conforms to SPEC-VENDOR-NODE-V1: implements the four common verbs
(get_capabilities, heartbeat, estop, release_control) plus 18 vendor
verbs across motion / safety / bms / light / audio / system / state /
diagnostics families.

Unlike the A2 sibling (HTTP/AimRT REST), the X2 speaks AimDK over ROS2:
every vendor service is an `aimdk_msgs` srv reached through
``AgibotX2Client.call_service(service_path, request)`` and every stream
input is an `aimdk_msgs`/`aima` topic read via ``client.latest(topic)``.
The rclpy seam lives entirely in client/; node.py is transport-agnostic
and fully testable offline via FakeRclpyClient (X2_FAKE_ROS=1).

Lifecycle (per spec §12):
  - start(): publishes the capabilities advert exactly once, then
    spawns two daemon workers (1 Hz state poll, 10 Hz watchdog tick).
  - Event loop: on_event() processes cmd_request envelopes per §7,
    dispatches to per-verb handlers, publishes cmd_response.
  - stop(): signals workers to drain.

Mode C (importable client without dora) lives entirely in client/;
node.py is Mode A only.
"""

from __future__ import annotations

import json
import logging
import os
import threading
import time as _time
import time
from datetime import datetime, timezone
from typing import Any, Callable, Optional

import pyarrow as pa

from agibot_x2_node._watchdog import HeartbeatWatchdog
from agibot_x2_node.client.rclpy import (
    AgibotX2Client,
    AgibotX2Error,
    AgibotX2ServiceError,
)
from agibot_x2_node.client.state import X2StateCache
from agibot_x2_node.client.types import HandType, X2ErrorCode, X2Mode, X2State
from agibot_x2_node.controller_guard import AgibotX2ControllerGuard

logger = logging.getLogger(__name__)

NODE_VERSION = "0.1.0"
VENDOR = "agibot"
MODEL = "x2"
SUPPORTED_SPEC_MAJOR = 1
SDK_VERSION = "0.9.0"  # AgiBot X2 AimDK version

# X2 AimDK service paths (Interface index, URL-decoded). Centralised so the
# handlers and the state cache agree on the exact strings.
SRV_SET_MC_ACTION = "/aimdk_msgs/srv/SetMcAction"
SRV_GET_MC_ACTION = "/aimdk_msgs/srv/GetMcAction"
SRV_SET_PRESET_MOTION = "/aimdk_msgs/srv/SetMcPresetMotion"
SRV_GET_HAND_TYPE = "/aimdk_msgs/srv/GetHandType"
SRV_SET_INPUT_SOURCE = "/aimdk_msgs/srv/SetMcInputSource"
SRV_PLAY_TTS = "/aimdk_msgs/srv/PlayTts"
SRV_LED_STRIP = "/aimdk_msgs/srv/LedStripCommand"
TOPIC_LOCOMOTION_VEL = "/aima/mc/locomotion/velocity"
TOPIC_HAND_COMMAND = "/aima/hal/joint/hand/command"
TOPIC_HAND_STATE = "/aima/hal/joint/hand/state"
TOPIC_PMU_STATE = "/aima/hal/pmu/state"

# Canonical list of advertised verbs. MUST equal the keys of self._handlers.
# A test (test_advert_handlers_parity) enforces this.
_ADVERTISED_VERBS = (
    # Common (spec §8.1)
    "robot.get_capabilities",
    "robot.heartbeat",
    "robot.estop",
    "robot.release_control",
    # Vendor — motion
    "vendor.agibot.x2.motion.set_action",
    "vendor.agibot.x2.motion.get_action",
    "vendor.agibot.x2.motion.planning_move",
    "vendor.agibot.x2.motion.set_neck",
    "vendor.agibot.x2.motion.get_neck",
    "vendor.agibot.x2.motion.set_hand",
    "vendor.agibot.x2.motion.get_hand",
    # Vendor — safety
    "vendor.agibot.x2.safety.get_emergency",
    "vendor.agibot.x2.safety.get_alerts",
    "vendor.agibot.x2.safety.clear_alert",
    # Vendor — bms
    "vendor.agibot.x2.bms.get_state",
    # Vendor — light
    "vendor.agibot.x2.light.set",
    "vendor.agibot.x2.light.get",
    # Vendor — audio
    "vendor.agibot.x2.audio.tts",
    "vendor.agibot.x2.audio.stop",
    # Vendor — system
    "vendor.agibot.x2.system.get_state",
    # Vendor — state (RPC alternative to the robot.state stream; same payload)
    "vendor.agibot.x2.state.get_snapshot",
    # Vendor — diagnostics (uptime + version, no external service hops)
    "vendor.agibot.x2.diagnostics.ping",
)

# SPEC-VENDOR-NODE-V1 v1.1: per-verb safety_tier. Defaults match spec §8.5.
_VERB_SAFETY_TIER: dict[str, str] = {
    # Common verbs (SPEC §8.1)
    "robot.get_capabilities": "observe",
    "robot.heartbeat": "observe",
    "robot.estop": "emergency_override",
    "robot.release_control": "emergency_override",
    # Motion (7 verbs) → safe_motion
    "vendor.agibot.x2.motion.set_action": "safe_motion",
    "vendor.agibot.x2.motion.get_action": "safe_motion",
    "vendor.agibot.x2.motion.planning_move": "safe_motion",
    "vendor.agibot.x2.motion.set_neck": "safe_motion",
    "vendor.agibot.x2.motion.get_neck": "safe_motion",
    "vendor.agibot.x2.motion.set_hand": "safe_motion",
    "vendor.agibot.x2.motion.get_hand": "safe_motion",
    # Safety (3 verbs) → safe_motion (motion-adjacent)
    "vendor.agibot.x2.safety.get_emergency": "safe_motion",
    "vendor.agibot.x2.safety.get_alerts": "safe_motion",
    "vendor.agibot.x2.safety.clear_alert": "safe_motion",
    # BMS (1 verb) → safe_motion
    "vendor.agibot.x2.bms.get_state": "safe_motion",
    # Light (2 verbs) → observe
    "vendor.agibot.x2.light.set": "observe",
    "vendor.agibot.x2.light.get": "observe",
    # Audio (2 verbs) → observe
    "vendor.agibot.x2.audio.tts": "observe",
    "vendor.agibot.x2.audio.stop": "observe",
    # System (1 verb) → safe_motion
    "vendor.agibot.x2.system.get_state": "safe_motion",
    # State (1 verb) → observe (informational only)
    "vendor.agibot.x2.state.get_snapshot": "observe",
    # Diagnostics (1 verb) → observe (informational only)
    "vendor.agibot.x2.diagnostics.ping": "observe",
}

_DEFAULT_VERB_SAFETY_TIER = "safe_motion"

# Start thresholds from AimDK_X2 locomotion docs (§5.1.2). The first non-zero
# locomotion command from rest must clear at least one of these.
_START_THRESHOLD_FWD = 0.09
_START_THRESHOLD_LATERAL = 0.60
_START_THRESHOLD_ANGULAR = 0.03


def _decode_hand_type(raw: Any) -> HandType:
    """Decode the GetHandType response int field into HandType.

    Per the AimDK docs: 0x0=None, 0x1=Dexterous Hand, 0x2=Gripper, 0xFF=Error.
    """
    try:
        v = int(raw)
    except (TypeError, ValueError):
        return HandType.ERROR
    if v == 0x00:
        return HandType.NONE
    if v == 0x01:
        return HandType.DEXTEROUS
    if v == 0x02:
        return HandType.GRIPPER
    return HandType.ERROR


def _below_start_threshold(forward: float, lateral: float, angular: float) -> bool:
    """True iff the robot is starting from rest and no axis clears its
    start threshold."""
    return (
        abs(forward) < _START_THRESHOLD_FWD
        and abs(lateral) < _START_THRESHOLD_LATERAL
        and abs(angular) < _START_THRESHOLD_ANGULAR
    )


def _resolve_verb_safety_tier(verb: str) -> str:
    """Return the SPEC-V1 1.1 safety_tier for a verb.

    Explicit entries in _VERB_SAFETY_TIER are checked first. Pattern-based
    fallback (spec §8.5) applies for known prefixes. Final conservative default
    is safe_motion for unknown verbs.
    """
    if verb in _VERB_SAFETY_TIER:
        return _VERB_SAFETY_TIER[verb]
    # Pattern fallback (spec §8.5):
    if verb.startswith("vendor.agibot.x2.motion.") or \
       verb.startswith("vendor.agibot.x2.nav.") or \
       verb.startswith("vendor.agibot.x2.fsm.switch_"):
        return "safe_motion"
    if verb.startswith("vendor.agibot.x2.audio.") or \
       verb.startswith("vendor.agibot.x2.led."):
        return "observe"
    if verb.startswith("vendor.agibot.x2.joint.") or \
       verb.startswith("vendor.agibot.x2.servo."):
        return "full_actuation"
    return _DEFAULT_VERB_SAFETY_TIER


class AgibotX2Node:
    """Dora node implementing SPEC-VENDOR-NODE-V1 for an AgiBot X2.

    Constructor reads from environment (ROBOT_ID, ROS_DOMAIN_ID,
    INPUT_SOURCE_*, HEARTBEAT_TIMEOUT_MS). Pass `client` to inject a test
    AgibotX2Client (typically wrapping a FakeRclpyClient transport). With
    X2_FAKE_ROS=1 and no injected client, an offline FakeRclpyClient is
    used; otherwise the real rclpy transport is built lazily on first use.
    """

    def __init__(self, *, client: Optional[AgibotX2Client] = None) -> None:
        self._robot_id = os.environ["ROBOT_ID"]
        self._input_source_name = os.environ.get("INPUT_SOURCE_NAME", "arp-x2-bridge")
        self._input_source_priority = int(os.environ.get("INPUT_SOURCE_PRIORITY", "50"))
        self._input_source_timeout_ms = int(os.environ.get("INPUT_SOURCE_TIMEOUT_MS", "2000"))
        self._ros_domain_id = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        heartbeat_timeout_ms = int(os.environ.get("HEARTBEAT_TIMEOUT_MS", "1000"))
        self._heartbeat_timeout_ms = heartbeat_timeout_ms

        if client is not None:
            self._client = client
        elif os.environ.get("X2_MUJOCO_SIM") == "1":
            from agibot_x2_node.client.mujoco_sim import MujocoX2Transport  # noqa: PLC0415
            self._client = AgibotX2Client(
                transport=MujocoX2Transport(
                    scene_path=os.environ.get("X2_MUJOCO_SCENE", ""),
                    viewer=os.environ.get("X2_MUJOCO_VIEWER") == "1",
                    realtime=os.environ.get("X2_MUJOCO_REALTIME", "1") != "0",
                ),
                ros_domain_id=self._ros_domain_id,
            )
        elif os.environ.get("X2_FAKE_ROS") == "1":
            from agibot_x2_node._offline_rclpy import FakeRclpyClient  # noqa: PLC0415
            self._client = AgibotX2Client(
                transport=FakeRclpyClient(), ros_domain_id=self._ros_domain_id
            )
        else:
            # transport=None → AgibotX2Client builds the real rclpy transport lazily
            self._client = AgibotX2Client(transport=None, ros_domain_id=self._ros_domain_id)

        self._slot_lock = threading.Lock()
        self._slot_holder: Optional[str] = None

        # Spec §7.1: per-request_id dedup cache; identical responses returned
        # for duplicate request_ids within a 5-minute window.
        self._dedup_cache: dict[str, tuple[float, dict]] = {}
        self._dedup_window_s = 300.0
        self._dedup_lock = threading.Lock()

        # Watchdog uses seconds; spec gives ms. 0 disables (FR-LIFE-3).
        if heartbeat_timeout_ms > 0:
            self._watchdog: Optional[HeartbeatWatchdog] = HeartbeatWatchdog(
                timeout_s=heartbeat_timeout_ms / 1000.0,
                on_timeout=self._on_deadman,
            )
        else:
            self._watchdog = None

        # Hand-type cache populated at start() via GetHandType (Task 9/23);
        # defaults to NONE so offline tests don't need a probe.
        self._hand_type_left: HandType = HandType.NONE
        self._hand_type_right: HandType = HandType.NONE
        # State cache: GetMcAction service + PMU topic latest() (Task 8).
        self._state_cache = X2StateCache(
            client=self._client,
            hand_left=self._hand_type_left,
            hand_right=self._hand_type_right,
            failures_to_unhealthy=5,
        )

        self._state_seq = 0
        self._safety_seq = 0
        self._seq_lock = threading.Lock()
        # For vendor.agibot.x2.diagnostics.ping uptime reporting.
        self._start_time_monotonic = _time.monotonic()
        self._started = False
        self._stop_event = threading.Event()
        self._workers: list[threading.Thread] = []
        self._vendor_unreachable_published = False
        self._input_source_registered = False
        self._locomotion_started = False

        self._handlers: dict[str, Callable[[dict, dict, Any], dict]] = {
            "robot.get_capabilities": self._h_get_capabilities,
            "robot.heartbeat": self._h_heartbeat,
            "robot.estop": self._h_estop,
            "robot.release_control": self._h_release_control,
            # --- BMS ---
            "vendor.agibot.x2.bms.get_state": self._h_bms_get_state,
            # --- Light ---
            "vendor.agibot.x2.light.set": self._h_light_set,
            "vendor.agibot.x2.light.get": self._h_light_get,
            # --- Audio ---
            "vendor.agibot.x2.audio.tts": self._h_audio_tts,
            "vendor.agibot.x2.audio.stop": self._h_audio_stop,
            # --- System ---
            "vendor.agibot.x2.system.get_state": self._h_system_get_state,
            # --- State (RPC equivalent of the streamed robot.state payload) ---
            "vendor.agibot.x2.state.get_snapshot": self._h_state_get_snapshot,
            # --- Diagnostics (no external service hops) ---
            "vendor.agibot.x2.diagnostics.ping": self._h_diagnostics_ping,
            # --- Safety ---
            "vendor.agibot.x2.safety.get_emergency": self._h_safety_get_emergency,
            "vendor.agibot.x2.safety.get_alerts": self._h_safety_get_alerts,
            "vendor.agibot.x2.safety.clear_alert": self._h_safety_clear_alert,
            # --- Motion ---
            "vendor.agibot.x2.motion.set_action": self._h_motion_set_action,
            "vendor.agibot.x2.motion.get_action": self._h_motion_get_action,
            "vendor.agibot.x2.motion.planning_move": self._h_motion_planning_move,
            "vendor.agibot.x2.motion.set_neck": self._h_motion_set_neck,
            "vendor.agibot.x2.motion.get_neck": self._h_motion_get_neck,
            "vendor.agibot.x2.motion.set_hand": self._h_motion_set_hand,
            "vendor.agibot.x2.motion.get_hand": self._h_motion_get_hand,
        }

    # ---- dora event loop ----

    def on_event(self, event: dict[str, Any], node: Any) -> None:
        """Dora pushes one event at a time. We only act on INPUT events for cmd_request."""
        if event.get("type") != "INPUT":
            return
        if event.get("id") != "cmd_request":
            return

        value = event.get("value")
        if value is None:
            return
        try:
            decoded = value.to_pylist() if hasattr(value, "to_pylist") else list(value)
            if not decoded:
                return
            envelope = json.loads(decoded[0]) if isinstance(decoded[0], str) else decoded[0]
        except (json.JSONDecodeError, TypeError, IndexError):
            logger.exception("failed to decode cmd_request value")
            return

        # Spec §6.1: target filtering — silent drop for foreign targets
        if envelope.get("target") != self._robot_id:
            return

        # Spec §7.1: spec_version major check
        spec_version = envelope.get("spec_version", "1.0.0")
        if not _spec_major_compatible(spec_version, SUPPORTED_SPEC_MAJOR):
            response = self._error_response(
                envelope,
                "SPEC_MAJOR_MISMATCH",
                f"spec_version {spec_version!r} not compatible with 1.x.x",
            )
            self._send_response(node, response)
            return

        # Spec §7.1: request_id dedup. Identical responses (byte-for-byte —
        # including the original `ts`) MUST be returned for duplicate
        # request_ids inside a 5-minute window.
        req_id = envelope.get("request_id", "") or ""
        if req_id:
            with self._dedup_lock:
                now = time.monotonic()
                self._dedup_cache = {
                    k: (ts, resp)
                    for k, (ts, resp) in self._dedup_cache.items()
                    if now - ts < self._dedup_window_s
                }
                cached = self._dedup_cache.get(req_id)
                if cached is not None:
                    _, cached_response = cached
                    self._send_response(node, cached_response)
                    return

        # Dispatch
        verb = envelope.get("verb", "")
        handler = self._handlers.get(verb)
        if handler is None:
            response = self._error_response(
                envelope, "VERB_UNSUPPORTED", f"no handler for verb {verb!r}"
            )
        else:
            try:
                data = handler(envelope.get("params") or {}, envelope, node)
                response = self._ok_response(envelope, data)
            except _VendorError as exc:
                response = self._error_response(
                    envelope, "VENDOR_ERROR", exc.msg, {"vendor_code": exc.code}
                )
            except _ControllerBusyError as exc:
                response = self._error_response(envelope, "CONTROLLER_BUSY", str(exc))
            except _InvalidParamsError as exc:
                response = self._error_response(
                    envelope, "INVALID_PARAMS", exc.msg, exc.details or None
                )
            except _X2Error as exc:
                # Explicit SPEC §9 / X2 top-level code (HARDWARE_ABSENT,
                # NOT_IMPLEMENTED_IN_1_0, BELOW_START_THRESHOLD, …).
                response = self._error_response(
                    envelope, exc.code, exc.msg, exc.details or None
                )
            except Exception as exc:  # noqa: BLE001
                logger.exception("handler for %s raised", verb)
                response = self._error_response(
                    envelope, "INTERNAL", f"{type(exc).__name__}: {exc}"
                )

        # Cache the response for spec §7.1 dedup (success OR error).
        if req_id:
            with self._dedup_lock:
                self._dedup_cache[req_id] = (time.monotonic(), response)

        self._send_response(node, response)

    # ---- common verb handlers ----

    def _h_get_capabilities(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        return self._build_capabilities_advert()

    def _h_heartbeat(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        if self._watchdog is not None:
            self._watchdog.beat()
        return {"ok": True, "deadline_ms": self._heartbeat_timeout_ms}

    def _h_estop(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        reason = (params or {}).get("reason", "estop")
        # Hard safe-stop: PASSIVE_DEFAULT removes all torque (spec §8.1 estop).
        self._invoke_set_action(X2Mode.PASSIVE_DEFAULT)
        with self._slot_lock:
            if self._slot_holder is not None:
                if self._watchdog is not None:
                    self._watchdog.set_motion_active(False)
                self._slot_holder = None
        self._publish_safety_event(dora_node, {
            "ts": _now_iso(),
            "kind": "estop_engaged",
            "reason": reason,
        })
        return {"applied": True}

    def _h_release_control(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        caller = _caller_id(envelope)
        with self._slot_lock:
            if self._slot_holder is not None and self._slot_holder != caller:
                return {"applied": False, "reason": "caller does not hold motion slot"}
            if self._slot_holder is None:
                return {"applied": True}
            if self._watchdog is not None:
                self._watchdog.set_motion_active(False)
            self._slot_holder = None
        # Drop to damping (upright safe stop — safer than passive for a humanoid).
        self._invoke_set_action(X2Mode.DAMPING_DEFAULT)
        return {"applied": True}

    # ---- helpers ----

    def _build_capabilities_advert(self) -> dict:
        return {
            "envelope_version": "1.0",
            "spec_version": "1.0.0",
            "robot_id": self._robot_id,
            "vendor": VENDOR,
            "model": MODEL,
            "sdk_version": SDK_VERSION,
            "node_version": NODE_VERSION,
            "ts": _now_iso(),
            "dof": {
                "arms": 14, "legs": 12, "waist": 1, "neck": 2,
                "hands": {"left": str(self._hand_type_left.value),
                          "right": str(self._hand_type_right.value)},
            },
            "safety": {
                "heartbeat_timeout_ms": self._heartbeat_timeout_ms,
                "estop_action": "SetMcAction(PASSIVE_DEFAULT)",
                "release_action": "SetMcAction(DAMPING_DEFAULT)",
                "watchdog_action": "SetMcAction(DAMPING_DEFAULT)",
            },
            "commands": [
                {
                    "verb": v,
                    "safety_tier": _resolve_verb_safety_tier(v),
                }
                for v in _ADVERTISED_VERBS
            ],
            "streams": [
                {
                    "name": "robot.state",
                    "schema": "vendor.agibot.x2.state.v1",
                    "rate_hz": 1.0,
                },
                {
                    "name": "robot.safety_event",
                    "schema": "robot.safety_event.v1",
                    "rate_hz": "on-event",
                },
            ],
        }

    def _invoke_set_action(self, mode: X2Mode) -> None:
        """Call SetMcAction with this node's input source; translate errors."""
        self._invoke_service(SRV_SET_MC_ACTION, {
            "source": self._input_source_name,
            "action_desc": mode.value,
        })

    # ---- BMS verb handlers ----

    def _h_bms_get_state(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # X2 surfaces battery via the cached PMU topic snapshot (no service).
        snap = self._client.latest(TOPIC_PMU_STATE) or {}
        return {
            "battery_pct": snap.get("battery_pct"),
            "voltage": snap.get("voltage"),
            "current": snap.get("current"),
            "temp": snap.get("temp"),
            "charging": bool(snap.get("charging", False)),
        }

    # ---- Light verb handlers ----

    def _h_light_set(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # Non-motion write — no slot claim needed.
        self._invoke_service("/aimdk_msgs/srv/SetLedStrip", params or {})
        return {"applied": True}

    def _h_light_get(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        resp = self._invoke_service("/aimdk_msgs/srv/GetLedStrip", {})
        return resp.payload

    # ---- Audio verb handlers ----

    def _h_audio_tts(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        p = params or {}
        if "text" not in p:
            raise _InvalidParamsError(code=400, msg="params.text required")
        self._invoke_service("/aimdk_msgs/srv/PlayTts", {
            "text": str(p["text"]),
            "voice": str(p.get("voice", "")),
            "volume": float(p.get("volume", 1.0)),
        })
        return {"applied": True}

    def _h_audio_stop(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        self._invoke_service("/aimdk_msgs/srv/StopAudio", {})
        return {"applied": True}

    # ---- Safety verb handlers ----

    def _h_safety_get_emergency(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # Derived: X2 1.0 has no dedicated emergency service. Emergency is true
        # iff the cached motion mode is a safe-stop mode (passive or damping).
        state = self._state_cache.poll_once()
        emergency = state.action in (X2Mode.PASSIVE_DEFAULT, X2Mode.DAMPING_DEFAULT)
        return {"emergency": emergency, "action": state.action.value}

    def _h_safety_get_alerts(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # Fault & System Management module is "Coming Soon" in AimDK_X2 0.9.0.
        return {"alerts": []}

    def _h_safety_clear_alert(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        return {"applied": False, "reason": "no alert source in AimDK_X2 v0.9.0"}

    # ---- Motion verb handlers ----

    def _h_motion_set_action(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        raw = (params or {}).get("action")
        if not isinstance(raw, str):
            raise _InvalidParamsError(code=400, msg="params.action required (string)")
        try:
            mode = X2Mode(raw)
        except ValueError:
            raise _InvalidParamsError(
                code=400,
                msg=f"unknown action {raw!r}; allowed: {[m.value for m in X2Mode]}",
            )
        caller = _caller_id(envelope)
        self._claim_motion_slot(caller)
        self._invoke_set_action(mode)
        return {"applied": True, "action": mode.value}

    def _h_motion_get_action(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        resp = self._invoke_service(SRV_GET_MC_ACTION, {})
        out: dict[str, Any] = {
            "action": resp.payload.get("action_desc", "unknown"),
            "action_status": resp.payload.get("action_status", "unknown"),
        }
        if "sim_base_pose" in resp.payload:
            out["sim_base_pose"] = resp.payload["sim_base_pose"]
        if "sim_step_count" in resp.payload:
            out["sim_step_count"] = resp.payload["sim_step_count"]
        return out

    def _h_motion_planning_move(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # Locomotion velocity is published under our MC input source; without a
        # registered source the X2 MC would silently ignore it (spec §11).
        if not self._input_source_registered:
            raise _X2Error(
                X2ErrorCode.INPUT_SOURCE_NOT_REGISTERED.value,
                "MC input source not registered; planning_move unavailable",
            )
        p = params or {}
        fwd = float(p.get("forward_velocity", p.get("forward", 0.0)))
        lat = float(p.get("lateral_velocity", p.get("lateral", 0.0)))
        ang = float(p.get("angular_velocity", p.get("angular", 0.0)))
        caller = _caller_id(envelope)
        self._claim_motion_slot(caller)
        # X2-specific: from rest, the first command must clear a start
        # threshold (design spec §11). An explicit all-zero command is the
        # documented "stop" sentinel and is always allowed.
        if not self._locomotion_started and _below_start_threshold(fwd, lat, ang):
            if not (fwd == 0.0 and lat == 0.0 and ang == 0.0):
                raise _X2Error(
                    X2ErrorCode.BELOW_START_THRESHOLD.value,
                    f"first locomotion command below start thresholds "
                    f"(forward≥{_START_THRESHOLD_FWD}, "
                    f"lateral≥{_START_THRESHOLD_LATERAL}, "
                    f"angular≥{_START_THRESHOLD_ANGULAR})",
                )
        self._client.publish(
            TOPIC_LOCOMOTION_VEL,
            {
                "source": self._input_source_name,
                "forward_velocity": fwd,
                "lateral_velocity": lat,
                "angular_velocity": ang,
            },
        )
        if fwd != 0.0 or lat != 0.0 or ang != 0.0:
            self._locomotion_started = True
        return {"applied": True}

    def _h_motion_set_neck(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        # Spec §5.2: neck routes through Joint Control (deferred to 1.1). The
        # verb is advertised for parity but returns a typed error so consumers
        # can detect the gap programmatically.
        raise _X2Error(
            X2ErrorCode.NOT_IMPLEMENTED_IN_1_0.value,
            "set_neck is not implemented in 1.0; wired via joint control in 1.1",
        )

    def _h_motion_get_neck(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        raise _X2Error(
            X2ErrorCode.NOT_IMPLEMENTED_IN_1_0.value,
            "get_neck is not implemented in 1.0; wired via joint control in 1.1",
        )

    def _h_motion_set_hand(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        data = (params or {}).get("data")
        if not isinstance(data, dict):
            raise _InvalidParamsError(code=400, msg="params.data required (object)")
        caller = _caller_id(envelope)
        self._claim_motion_slot(caller)
        applied: dict[str, bool] = {}
        for side, payload in data.items():
            if side not in ("left", "right"):
                raise _InvalidParamsError(
                    code=400, msg=f"data.{side} unknown (allowed: left, right)")
            cached_type = (
                self._hand_type_left if side == "left" else self._hand_type_right
            )
            if cached_type in (HandType.NONE, HandType.ERROR):
                raise _X2Error(
                    X2ErrorCode.HARDWARE_ABSENT.value,
                    f"hand absent or in error on side {side}",
                    {"side": side, "hand_type": cached_type.value},
                )
            if not isinstance(payload, dict):
                raise _InvalidParamsError(code=400, msg=f"data.{side} must be an object")
            has_dex = "agi_hand" in payload
            has_grip = "gripper" in payload
            if has_dex and has_grip:
                raise _InvalidParamsError(
                    code=400, msg=f"data.{side}: ambiguous_variant — both "
                                  f"agi_hand and gripper present",
                    details={"reason": "ambiguous_variant"},
                )
            if not has_dex and not has_grip:
                raise _InvalidParamsError(
                    code=400, msg=f"data.{side}: payload must include agi_hand or gripper")
            if cached_type == HandType.DEXTEROUS and not has_dex:
                raise _InvalidParamsError(
                    code=400, msg=f"data.{side}: expected agi_hand for a dexterous hand",
                    details={"expected_variant": "agi_hand", "got": "gripper"},
                )
            if cached_type == HandType.GRIPPER and not has_grip:
                raise _InvalidParamsError(
                    code=400, msg=f"data.{side}: expected gripper for a gripper hand",
                    details={"expected_variant": "gripper", "got": "agi_hand"},
                )
            if has_dex:
                self._invoke_service("/aimdk_msgs/srv/SetAgiHand",
                                     {"side": side, **payload["agi_hand"]})
            else:
                self._invoke_service("/aimdk_msgs/srv/SetGripper",
                                     {"side": side, **payload["gripper"]})
            applied[side] = True
        return {"applied": applied}

    def _h_motion_get_hand(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        out: dict[str, dict] = {
            "left": {"hand_type": self._hand_type_left.value},
            "right": {"hand_type": self._hand_type_right.value},
        }
        for side, cached_type in (("left", self._hand_type_left),
                                  ("right", self._hand_type_right)):
            if cached_type == HandType.DEXTEROUS:
                resp = self._invoke_service("/aimdk_msgs/srv/GetAgiHand", {"side": side})
                out[side]["agi_hand"] = resp.payload
            elif cached_type == HandType.GRIPPER:
                resp = self._invoke_service("/aimdk_msgs/srv/GetGripper", {"side": side})
                out[side]["gripper"] = resp.payload
        return out

    # ---- System verb handlers ----

    def _h_system_get_state(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        state = self._state_cache.poll_once()
        pmu = self._client.latest(TOPIC_PMU_STATE) or {}
        return {
            "mode": state.action.value,
            "hand_type_left": state.hand_type_left.value,
            "hand_type_right": state.hand_type_right.value,
            "pmu": {
                "battery_pct": pmu.get("battery_pct"),
                "voltage": pmu.get("voltage"),
            },
            "uptime_s": int(_time.monotonic() - self._start_time_monotonic),
            "node_version": NODE_VERSION,
            "sdk_version": SDK_VERSION,
        }

    # ---- State snapshot (RPC alternative to the robot.state stream) ----

    def _h_state_get_snapshot(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        state = self._state_cache.poll_once()
        return {
            "ts": int(_time.time() * 1000),
            "action": state.action.value,
            "action_desc": state.action_desc,
            "action_status": state.action_status,
            "hand_type_left": state.hand_type_left.value,
            "hand_type_right": state.hand_type_right.value,
            "pmu": {
                "battery_pct": state.battery_pct,
                "voltage": state.voltage,
                "current": state.current,
                "temp": state.temp,
                "charging": state.charging,
            },
            "uptime_s": int(_time.monotonic() - self._start_time_monotonic),
        }

    # ---- Diagnostics ping ----

    def _h_diagnostics_ping(self, params: dict, envelope: dict, dora_node: Any) -> dict:
        """Trivial health check — no external vendor service calls.

        Returns vendor identity + uptime + a server-side timestamp so
        clients can measure WAN round-trip latency end-to-end.
        """
        return {
            "ok": True,
            "vendor": VENDOR,
            "model": MODEL,
            "node_version": NODE_VERSION,
            "spec_major": SUPPORTED_SPEC_MAJOR,
            "sdk_version": SDK_VERSION,
            "uptime_s": int(_time.monotonic() - self._start_time_monotonic),
            "server_ts_ms": int(_time.time() * 1000),
            "echo": (params or {}).get("echo", ""),  # caller-provided round-trip token
        }

    # ---- slot / watchdog helpers ----

    def _claim_motion_slot(self, caller: str) -> None:
        """Claim the controller slot for `caller`.

        Raises _ControllerBusyError if a different caller already holds the slot.
        Activates the watchdog (set_motion_active=True) on a fresh claim so
        the heartbeat lapse → safe-stop path is armed. No-op if caller already
        holds (re-entrant commands from the same controller are fine).
        """
        with self._slot_lock:
            held_by = self._slot_holder
            if held_by is None:
                self._slot_holder = caller
            elif held_by != caller:
                raise _ControllerBusyError(
                    f"controller slot held by {held_by!r}; caller {caller!r} must wait"
                )
            newly_claimed = (held_by is None)
        if newly_claimed and self._watchdog is not None:
            self._watchdog.set_motion_active(True)

    # ---- invoke helpers ----

    def _invoke_service(self, service: str, payload: dict) -> Any:
        """All X2 services go through AgibotX2Client.call_service; translate
        vendor errors to typed exceptions for the on_event mapper."""
        try:
            return self._client.call_service(service, payload or {})
        except AgibotX2ServiceError as exc:
            raise _VendorError(exc.code, exc.msg) from exc
        except AgibotX2Error as exc:
            raise _VendorError(-1, f"rclpy error: {exc}") from exc

    def _on_deadman(self) -> None:
        """Watchdog miss: bring the robot to a safe damping hold (upright
        damping is safer than passive collapse for a humanoid), then disarm
        motion and clear the slot. Does NOT publish — that's
        tick_watchdog_once's job.
        """
        try:
            self._invoke_set_action(X2Mode.DAMPING_DEFAULT)
        except Exception as exc:  # noqa: BLE001
            logger.error("watchdog: SetMcAction(DAMPING_DEFAULT) failed: %s", exc)
        with self._slot_lock:
            if self._slot_holder is not None:
                if self._watchdog is not None:
                    self._watchdog.set_motion_active(False)
                self._slot_holder = None

    # ---- lifecycle: start / stop / state stream / watchdog ----

    def start(self, dora_node: Any) -> None:
        """Publish capabilities advert (spec §12.1) and start background workers.

        Idempotent: a second call is a no-op. Must be called before the
        event loop begins consuming cmd_request events. Input-source
        registration + hand-type probe are layered in by Tasks 9/23.
        """
        if self._started:
            return
        # Refuse to start if the X2 ROS graph is unreachable.
        AgibotX2ControllerGuard(self._client).check()

        # Hand-type probe (cached for the node lifetime; spec §6.3).
        try:
            resp = self._client.call_service(SRV_GET_HAND_TYPE, {})
            self._hand_type_left = _decode_hand_type(resp.payload.get("left_hands_type"))
            self._hand_type_right = _decode_hand_type(resp.payload.get("right_hands_type"))
            self._state_cache.update_hand_types(self._hand_type_left, self._hand_type_right)
        except (AgibotX2Error, AgibotX2ServiceError) as exc:
            logger.warning("GetHandType failed at start: %s — defaulting to NONE", exc)

        # MC input-source registration (spec §6.1; arbitration via priority).
        try:
            self._client.call_service(SRV_SET_INPUT_SOURCE, {
                "action": "ADD",
                "input_source": {
                    "name": self._input_source_name,
                    "priority": self._input_source_priority,
                    "timeout": self._input_source_timeout_ms,
                },
            })
            self._input_source_registered = True
        except (AgibotX2Error, AgibotX2ServiceError) as exc:
            logger.error("SetMcInputSource ADD failed at start: %s", exc)
            self._input_source_registered = False

        # Capabilities advert (spec §12.1) — published once, after the probe so
        # the advert reflects the live hand types.
        advert = self._build_capabilities_advert()
        dora_node.send_output("capabilities", pa.array([json.dumps(advert)]))

        # State + watchdog workers (daemon so they don't block process exit).
        self._stop_event.clear()
        self._workers = [
            threading.Thread(
                target=self._state_loop,
                args=(dora_node,),
                name="agibot-x2-state-loop",
                daemon=True,
            ),
            threading.Thread(
                target=self._watchdog_loop,
                args=(dora_node,),
                name="agibot-x2-watchdog-loop",
                daemon=True,
            ),
        ]
        for t in self._workers:
            t.start()
        self._started = True

    def stop(self) -> None:
        """Signal workers to stop, drop to a safe hold, release the input
        source, and close the transport (all best-effort)."""
        self._stop_event.set()
        # Best-effort: drop to damping so the robot doesn't sit holding an
        # unbound velocity command after we relinquish control.
        try:
            self._invoke_set_action(X2Mode.DAMPING_DEFAULT)
        except Exception as exc:  # noqa: BLE001
            logger.warning("stop(): DAMPING_DEFAULT best-effort failed: %s", exc)
        # Release the registered input source.
        if self._input_source_registered:
            try:
                self._client.call_service(SRV_SET_INPUT_SOURCE, {
                    "action": "DELETE",
                    "input_source": {"name": self._input_source_name},
                })
            except Exception as exc:  # noqa: BLE001
                logger.warning("stop(): input source DELETE best-effort failed: %s", exc)
            finally:
                self._input_source_registered = False
        for t in self._workers:
            t.join(timeout=2.0)
        self._workers = []
        self._started = False
        try:
            self._client.close()
        except Exception as exc:  # noqa: BLE001
            logger.warning("stop(): client close failed: %s", exc)

    def publish_state_once(self, dora_node: Any) -> None:
        """Publish one robot.state envelope. Called by the 1 Hz state loop and
        exposed for deterministic testing. X2StateCache.poll_once never raises;
        a sustained read failure surfaces a one-shot vendor_unreachable safety
        event (spec §11)."""
        state = self._state_cache.poll_once()
        pmu = self._client.latest(TOPIC_PMU_STATE) or {}
        payload = {
            "ts": int(_time.time() * 1000),
            "action": state.action.value,
            "action_desc": state.action_desc,
            "action_status": state.action_status,
            "hand_type_left": state.hand_type_left.value,
            "hand_type_right": state.hand_type_right.value,
            "pmu": {
                "battery_pct": pmu.get("battery_pct"),
                "voltage": pmu.get("voltage"),
                "current": pmu.get("current"),
                "temp": pmu.get("temp"),
                "charging": bool(pmu.get("charging", False)),
            },
            "uptime_s": int(_time.monotonic() - self._start_time_monotonic),
        }
        self._publish_state(dora_node, payload)
        # Spec §11: emit vendor_unreachable once per unhealthy episode.
        if not self._state_cache.is_healthy():
            if not self._vendor_unreachable_published:
                self._publish_safety_event(dora_node, {
                    "event": "vendor_unreachable",
                    "details": {"consecutive_failures": self._state_cache.consecutive_failures},
                })
                self._vendor_unreachable_published = True
        elif self._vendor_unreachable_published:
            self._vendor_unreachable_published = False

    def tick_watchdog_once(self, dora_node: Any) -> bool:
        """One-shot watchdog tick. Exposed for deterministic testing.

        Returns True if the watchdog fired on this tick (deadman timeout
        detected). On fire, _on_deadman is called (safe-stop + slot clear)
        and a deadman_timeout safety event is published to dora_node.
        """
        if self._watchdog is None:
            return False
        with self._slot_lock:
            holder_before_tick = self._slot_holder
        fired = self._watchdog.tick()
        if fired:
            self._publish_safety_event(dora_node, {
                "event": "deadman_timeout",
                "controller": holder_before_tick,
            })
        return fired

    def _publish_state(self, dora_node: Any, payload: dict) -> None:
        with self._seq_lock:
            self._state_seq += 1
            seq = self._state_seq
        envelope = _stream_envelope(
            source=self._robot_id,
            stream="robot.state",
            schema="vendor.agibot.x2.state.v1",
            seq=seq,
            payload=payload,
        )
        dora_node.send_output("state", pa.array([json.dumps(envelope)]))

    def _publish_safety_event(self, dora_node: Any, payload: dict) -> None:
        with self._seq_lock:
            self._safety_seq += 1
            seq = self._safety_seq
        envelope = _stream_envelope(
            source=self._robot_id,
            stream="robot.safety_event",
            schema="robot.safety_event.v1",
            seq=seq,
            payload=payload,
        )
        dora_node.send_output("safety_event", pa.array([json.dumps(envelope)]))

    def _state_loop(self, dora_node: Any) -> None:
        """State poller worker thread — 1 Hz."""
        poll_period_s = 1.0
        while not self._stop_event.wait(poll_period_s):
            try:
                self.publish_state_once(dora_node)
            except Exception:
                logger.exception("state publish loop failed")

    def _watchdog_loop(self, dora_node: Any) -> None:
        """Watchdog tick worker thread — 10 Hz."""
        tick_period_s = 0.1
        while not self._stop_event.wait(tick_period_s):
            try:
                self.tick_watchdog_once(dora_node)
            except Exception:
                logger.exception("watchdog tick loop failed")

    def _ok_response(self, request: dict, data: dict) -> dict:
        response: dict[str, Any] = {
            "envelope_version": "1.0",
            "spec_version": request.get("spec_version", "1.0.0"),
            "request_id": request.get("request_id", ""),
            "ok": True,
            "code": "0",
            "msg": "",
            "ts": _now_iso(),
            "data": data,
        }
        trace = request.get("trace_id")
        if trace is not None:
            response["trace_id"] = trace
        return response

    def _error_response(
        self,
        request: dict,
        code: str,
        msg: str,
        extra_data: Optional[dict] = None,
    ) -> dict:
        response: dict[str, Any] = {
            "envelope_version": "1.0",
            "spec_version": request.get("spec_version", "1.0.0"),
            "request_id": request.get("request_id", ""),
            "ok": False,
            "code": code,
            "msg": msg,
            "ts": _now_iso(),
            "data": dict(extra_data) if extra_data else {},
        }
        trace = request.get("trace_id")
        if trace is not None:
            response["trace_id"] = trace
        return response

    def _send_response(self, node: Any, response: dict) -> None:
        node.send_output("cmd_response", pa.array([json.dumps(response)]))


# ---- internal exception types ----


class _VendorError(Exception):
    """Vendor SDK rejected the call; maps to spec code VENDOR_ERROR."""

    def __init__(self, code: int, msg: str) -> None:
        super().__init__(msg)
        self.code = code
        self.msg = msg


class _ControllerBusyError(Exception):
    """Slot held by another caller; maps to spec code CONTROLLER_BUSY."""


class _InvalidParamsError(Exception):
    """Bad/missing params; maps to spec code INVALID_PARAMS.

    Accepts either a bare message (`_InvalidParamsError("…")`) or the
    keyword form used across the motion handlers
    (`_InvalidParamsError(code=400, msg="…", details={...})`). `details`
    is surfaced in the flat response `data` block (SPEC §9). `str(exc)`
    yields the message in both cases.
    """

    def __init__(self, msg: str = "", *, code: int = 400,
                 details: Optional[dict] = None) -> None:
        super().__init__(msg)
        self.code = code
        self.msg = msg
        self.details = details or {}


class _X2Error(Exception):
    """Carries an explicit SPEC-VENDOR-NODE-V1 §9 / X2 top-level error code
    (e.g. HARDWARE_ABSENT, NOT_IMPLEMENTED_IN_1_0, BELOW_START_THRESHOLD) plus
    optional `details` surfaced in the flat response `data` block."""

    def __init__(self, code: str, msg: str, details: Optional[dict] = None) -> None:
        super().__init__(msg)
        self.code = code
        self.msg = msg
        self.details = details or {}


# ---- module helpers ----


def _spec_major_compatible(spec_version: str, supported_major: int) -> bool:
    try:
        major = int(spec_version.split(".", 1)[0])
    except (AttributeError, ValueError):
        return False
    return major == supported_major


def _caller_id(envelope: dict) -> str:
    """Identity of the request's caller for slot-ownership purposes.

    Per spec §7.1 `auth` is an object (may be empty); some clients send
    `null` explicitly. Falls back to request_id when no cmd_token.
    """
    auth = envelope.get("auth") or {}
    return auth.get("cmd_token") or envelope.get("request_id", "")


def _now_iso() -> str:
    return (
        datetime.now(timezone.utc)
        .isoformat(timespec="milliseconds")
        .replace("+00:00", "Z")
    )


def _stream_envelope(
    *, source: str, stream: str, schema: str, seq: int, payload: dict
) -> dict:
    """Build a §7.3 stream envelope."""
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "source": source,
        "stream": stream,
        "schema": schema,
        "seq": seq,
        "ts": _now_iso(),
        "payload": payload,
    }


def main() -> None:
    """Dora-rs entry point.

    Publishes capabilities advert on init (spec §12.1), spawns background
    workers (state-loop 1 Hz, watchdog-loop 10 Hz), then runs the dora
    event loop processing cmd_request events.

    Honors X2_FAKE_ROS=1 (read in the constructor) to use an offline
    FakeRclpyClient instead of opening a real rclpy transport — used for
    conformance runs and offline demos. Refined by Task 28.
    """
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "INFO"))

    node_impl = AgibotX2Node()
    from dora import Node  # lazy — Mode C-safe; dora not needed in client/  # noqa: PLC0415
    dora_node = Node()
    try:
        node_impl.start(dora_node)
        for event in dora_node:
            node_impl.on_event(event, dora_node)
    finally:
        node_impl.stop()
