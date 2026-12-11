"""End-to-end 3-process MuJoCo closed loop:
  Process 1: dora run (agibot-x2-dora-node [MujocoX2Transport] <-> arp_sdk.conformance.zenoh_bridge_node)
  Process 2: mcp-adapter serve --config host.x2.sim.json (vendor-spec/1 loopback HTTP)
  Process 3: real MCP ClientSession driving the humanoid and verifying MuJoCo physics + safety.
"""

from __future__ import annotations

import asyncio
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

SCENE_PATH = os.environ.get("X2_MUJOCO_SCENE", "")
_VENV_BIN = str(Path(sys.executable).parent)
DORA_BIN = (
    shutil.which("dora", path=_VENV_BIN)
    or shutil.which("dora")
    or str(Path.home() / ".cargo/bin/dora")
)
HAS_E2E_DEPS = (
    bool(SCENE_PATH)
    and Path(SCENE_PATH).is_file()
    and Path(DORA_BIN).is_file()
    and shutil.which("mcp-adapter", path=_VENV_BIN) is not None
)


def _free_loopback_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _terminate_proc(proc: subprocess.Popen, timeout: float = 8.0) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5.0)


@pytest.mark.skipif(not HAS_E2E_DEPS, reason="requires X2_MUJOCO_SCENE, dora binary, and mcp-adapter")
def test_e2e_three_process_mujoco_dora_zenoh_mcp(tmp_path: Path):
    httpx = pytest.importorskip("httpx")
    yaml = pytest.importorskip("yaml")
    from mcp.client.session import ClientSession
    from mcp.client.streamable_http import streamable_http_client

    asyncio.run(_run_e2e(tmp_path, httpx=httpx, yaml=yaml, ClientSession=ClientSession,
                         streamable_http_client=streamable_http_client))


async def _run_e2e(tmp_path: Path, *, httpx, yaml, ClientSession, streamable_http_client) -> None:
    zenoh_port = _free_loopback_port()
    zenoh_endpoint = f"tcp/127.0.0.1:{zenoh_port}"
    python_exe = sys.executable
    mcp_adapter_bin = str(Path(python_exe).parent / "mcp-adapter")

    # Build temporary dataflow.yml using exact venv python & ephemeral Zenoh port
    dataflow = {
        "nodes": [
            {
                "id": "zenoh_bridge",
                "path": python_exe,
                "args": "-m arp_sdk.conformance.zenoh_bridge_node",
                "env": {
                    "ROBOT_ID": "agibot-x2-001",
                    "ZENOH_LISTEN_ENDPOINT": zenoh_endpoint,
                    "ZENOH_BRIDGE_CAPABILITIES_REPUBLISH_S": "0.3",
                    "LOG_LEVEL": "INFO",
                },
                "inputs": {
                    "cmd_response": "agibot_x2/cmd_response",
                    "capabilities": "agibot_x2/capabilities",
                    "state": "agibot_x2/state",
                    "safety_event": "agibot_x2/safety_event",
                },
                "outputs": ["cmd_request"],
            },
            {
                "id": "agibot_x2",
                "path": python_exe,
                "args": "-m agibot_x2_node",
                "env": {
                    "ROBOT_ID": "agibot-x2-001",
                    "X2_MUJOCO_SIM": "1",
                    "X2_MUJOCO_SCENE": SCENE_PATH,
                    "X2_MUJOCO_REALTIME": "0",
                    "HEARTBEAT_TIMEOUT_MS": "1500",
                    "INPUT_SOURCE_NAME": "arp-x2-bridge",
                    "LOG_LEVEL": "INFO",
                },
                "inputs": {"cmd_request": "zenoh_bridge/cmd_request"},
                "outputs": ["cmd_response", "capabilities", "state", "safety_event"],
            },
        ]
    }
    dataflow_path = tmp_path / "dataflow-mujoco-zenoh.yml"
    dataflow_path.write_text(yaml.safe_dump(dataflow, sort_keys=False))

    profile = {
        "schema": "vendor-spec/1",
        "robot_id": "agibot-x2-001",
        "vendor": "agibot",
        "model": "x2",
        "simulation": True,
        "endpoint": {
            "transport": "zenoh",
            "connect_to": [zenoh_endpoint],
            "key_prefix": "robot/agibot-x2-001",
        },
        "heartbeat_interval_s": 0.3,
        "heartbeat_timeout_s": 1.5,
        "call_timeout_s": 5.0,
        "max_safety_tier": "safe_motion",
    }
    (tmp_path / "x2-mujoco.profile.json").write_text(json.dumps(profile, indent=2))

    host_cfg = {
        "vendor_profiles": ["x2-mujoco.profile.json"],
        "principals": [{"subject": "operator", "token_env": "X2_MCP_TOKEN"}],
        "grants": [
            {
                "principal": "operator",
                "robot_glob": "agibot-x2-*",
                "verb_allow": ["robot.*", "vendor.agibot.x2.*"],
            }
        ],
        "mcp": {
            "transport": "http",
            "host": "127.0.0.1",
            "port": 0,
            "mount_path": "/mcp",
            "allow_rearm": True,
            "keepalive_idle_s": None,
        },
    }
    host_cfg_path = tmp_path / "host.x2.sim.json"
    host_cfg_path.write_text(json.dumps(host_cfg, indent=2))

    clean_env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    clean_env["X2_MCP_TOKEN"] = "e2e-x2-secret-token"
    clean_env["X2_MUJOCO_SCENE"] = SCENE_PATH

    dora_log = (tmp_path / "dora.log").open("w")
    dora_proc = subprocess.Popen(
        [DORA_BIN, "run", str(dataflow_path)],
        env=clean_env,
        stdout=dora_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    mcp_proc: subprocess.Popen | None = None
    try:
        # Give Dora + MuJoCo + Zenoh bridge a moment to start listening
        mcp_proc = subprocess.Popen(
            [mcp_adapter_bin, "serve", "--config", str(host_cfg_path)],
            env=clean_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )

        # Read readiness JSON line from mcp-adapter stderr
        mcp_url = None
        deadline = time.monotonic() + 15.0
        assert mcp_proc.stderr is not None
        while time.monotonic() < deadline:
            line = await asyncio.to_thread(mcp_proc.stderr.readline)
            if not line:
                if mcp_proc.poll() is not None:
                    raise AssertionError(f"mcp-adapter exited early with rc={mcp_proc.returncode}")
                await asyncio.sleep(0.05)
                continue
            line = line.strip()
            if line.startswith("{"):
                payload = json.loads(line)
                if "mcp" in payload:
                    mcp_url = payload["mcp"]
                    break
        assert mcp_url is not None, "mcp-adapter did not announce readiness URL"

        async with httpx.AsyncClient(headers={"Authorization": "Bearer e2e-x2-secret-token"}) as http:
            async with streamable_http_client(mcp_url, http_client=http) as (read, write, _):
                async with ClientSession(read, write) as session:
                    await session.initialize()
                    tools = await session.list_tools()
                    assert {t.name for t in tools.tools} == {
                        "robot_vendor_discover",
                        "robot_vendor_state",
                        "robot_vendor_invoke",
                        "robot_vendor_estop",
                        "robot_vendor_rearm",
                    }

                    # 1. Poll discover until agibot-x2-001 is online with 22 verbs
                    disc_val = None
                    for _ in range(100):
                        res = await session.call_tool("robot_vendor_discover", {})
                        assert res.isError is False
                        robots = res.structuredContent["value"]
                        if robots and robots[0]["online"]:
                            disc_val = robots[0]
                            break
                        await asyncio.sleep(0.1)
                    assert disc_val is not None, f"robot never came online; dora log:\n{(tmp_path / 'dora.log').read_text()}"
                    assert disc_val["robot_id"] == "agibot-x2-001"
                    assert disc_val["latched"] is True
                    assert len(disc_val["commands"]) == 22

                    # 2. Wait for streamed state from 1 Hz loop
                    st_val = None
                    for _ in range(40):
                        st = await session.call_tool("robot_vendor_state", {"robot_id": "agibot-x2-001"})
                        assert st.isError is False
                        if st.structuredContent["value"]["state"] is not None:
                            st_val = st.structuredContent["value"]
                            break
                        await asyncio.sleep(0.1)
                    assert st_val is not None
                    assert st_val["state"]["pmu"]["battery_pct"] > 0

                    # 3. Observe verb allowed while latched
                    ping = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.diagnostics.ping",
                            "params": {"echo": "mujoco-e2e"},
                        },
                    )
                    assert ping.isError is False
                    assert ping.structuredContent["value"]["echo"] == "mujoco-e2e"

                    # 4. Motion verb blocked while latched
                    blocked = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.set_action",
                            "params": {"action": "LOCOMOTION_DEFAULT"},
                        },
                    )
                    assert blocked.isError is True
                    assert blocked.structuredContent["error"]["code"] == "STOP_LATCHED"

                    # 5. Rearm clears latch
                    rearm = await session.call_tool(
                        "robot_vendor_rearm",
                        {"robot_id": "agibot-x2-001", "reason": "e2e_rearm"},
                    )
                    assert rearm.isError is False
                    assert rearm.structuredContent["value"]["latched"] is False

                    # 6. Switch to LOCOMOTION_DEFAULT & drive via planning_move
                    act = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.set_action",
                            "params": {"action": "LOCOMOTION_DEFAULT"},
                        },
                    )
                    assert act.isError is False

                    move = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.planning_move",
                            "params": {"forward_velocity": 0.3, "angular_velocity": 0.2},
                        },
                    )
                    assert move.isError is False

                    # Verify real MuJoCo base displacement via motion.get_action
                    moved_pose = None
                    for _ in range(30):
                        ga = await session.call_tool(
                            "robot_vendor_invoke",
                            {
                                "robot_id": "agibot-x2-001",
                                "verb": "vendor.agibot.x2.motion.get_action",
                                "params": {},
                            },
                        )
                        assert ga.isError is False
                        pose = ga.structuredContent["value"].get("sim_base_pose", {})
                        if pose.get("x", 0.0) > 0.05 and abs(pose.get("yaw", 0.0)) > 0.02:
                            moved_pose = pose
                            break
                        await asyncio.sleep(0.05)
                    assert moved_pose is not None, "MuJoCo base pose did not advance during locomotion"

                    # 7. Drive left hand/wrist and verify real MuJoCo joint qpos readback
                    sh = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.set_hand",
                            "params": {
                                "data": {
                                    "left": {
                                        "agi_hand": {
                                            "wrist_pitch": 0.32,
                                            "fingers": [0.8, 0.8, 0.8, 0.8, 0.8],
                                        }
                                    }
                                }
                            },
                        },
                    )
                    assert sh.isError is False
                    wrist_pitch = 0.0
                    for _ in range(30):
                        gh = await session.call_tool(
                            "robot_vendor_invoke",
                            {
                                "robot_id": "agibot-x2-001",
                                "verb": "vendor.agibot.x2.motion.get_hand",
                                "params": {},
                            },
                        )
                        assert gh.isError is False
                        wrist_pitch = gh.structuredContent["value"]["left"]["agi_hand"]["joint_qpos"][
                            "left_wrist_pitch_joint"
                        ]
                        if wrist_pitch > 0.15:
                            break
                        await asyncio.sleep(0.05)
                    assert wrist_pitch > 0.15

                    # 8. Auxiliary verbs (light, audio, bms) + typed error propagation (set_neck)
                    lset = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.light.set",
                            "params": {"color": "cyan", "mode": "pulse"},
                        },
                    )
                    assert lset.isError is False
                    lget = await session.call_tool(
                        "robot_vendor_invoke",
                        {"robot_id": "agibot-x2-001", "verb": "vendor.agibot.x2.light.get", "params": {}},
                    )
                    assert lget.structuredContent["value"]["color"] == "cyan"

                    tts = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.audio.tts",
                            "params": {"text": "AgiBot X2 MuJoCo online"},
                        },
                    )
                    assert tts.isError is False

                    neck = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.set_neck",
                            "params": {"yaw": 0.1, "pitch": 0.0},
                        },
                    )
                    assert neck.isError is True
                    assert neck.structuredContent["error"]["code"] == "NOT_IMPLEMENTED_IN_1_0"

                    # 9. E-stop re-latches, drops robot to PASSIVE_DEFAULT, blocks further motion
                    es = await session.call_tool(
                        "robot_vendor_estop",
                        {"robot_id": "agibot-x2-001", "reason": "e2e_estop"},
                    )
                    assert es.isError is False
                    assert es.structuredContent["value"]["latched"] is True

                    snap = await session.call_tool(
                        "robot_vendor_invoke",
                        {"robot_id": "agibot-x2-001", "verb": "vendor.agibot.x2.state.get_snapshot", "params": {}},
                    )
                    assert snap.isError is False
                    assert snap.structuredContent["value"]["action"] == "PASSIVE_DEFAULT"

                    blocked2 = await session.call_tool(
                        "robot_vendor_invoke",
                        {
                            "robot_id": "agibot-x2-001",
                            "verb": "vendor.agibot.x2.motion.set_action",
                            "params": {"action": "STAND_DEFAULT"},
                        },
                    )
                    assert blocked2.isError is True
                    assert blocked2.structuredContent["error"]["code"] == "STOP_LATCHED"
                    print(
                        f"\n[E2E MUJOCO PASS] base_pose={moved_pose}, "
                        f"left_wrist_pitch_qpos={wrist_pitch:.4f}, post_estop_action=PASSIVE_DEFAULT"
                    )
    finally:
        if mcp_proc is not None:
            _terminate_proc(mcp_proc)
        _terminate_proc(dora_proc)
        dora_log.close()
