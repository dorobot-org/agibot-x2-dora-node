# agibot-x2-dora-node

AgiBot X2 humanoid vendor adapter for [Dora 1.0/1.1](https://github.com/dora-rs/dora) and [ARP SDK](https://github.com/dorobot-org/arp-sdk), conforming to `SPEC-VENDOR-NODE-V1` (`vendor-spec/1`).

Exposes the AgiBot X2 over a standard JSON wire envelope (`cmd_request`, `cmd_response`, `capabilities`, `state`, `safety_event`) with three transport backends:
1. **Real hardware (`rclpy` + `aimdk_msgs`)** — runs on the X2 development compute unit (never on motion-control PC1).
2. **MuJoCo 3D physics simulation (`X2_MUJOCO_SIM=1`)** — drives the official [`AgibotTech/agibot_x2_urdf`](https://github.com/AgibotTech/agibot_x2_urdf) MJCF model (`X2_URDF-v1.4.0/scene.xml`, loaded externally via `X2_MUJOCO_SCENE`).
3. **Offline fake transport (`X2_FAKE_ROS=1`)** — zero-dependency unit testing and conformance runs.

## Quick Start: MuJoCo 3D Simulation + ARP MCP Host

```bash
# 1. Clone the official AgiBot X2 MJCF assets (external, read-only)
git clone --depth 1 https://github.com/AgibotTech/agibot_x2_urdf.git /tmp/agibot_x2_urdf

# 2. Install agibot-x2-dora-node[sim] alongside arp-sdk, robot-gateway, and mcp-adapter
pip install -e ".[sim]"

# 3. Start the Dora 1.1 dataflow (AgiBot X2 MuJoCo node <-> ARP Zenoh bridge)
export X2_MUJOCO_SCENE=/tmp/agibot_x2_urdf/X2_URDF-v1.4.0/scene.xml
export X2_MUJOCO_VIEWER=1   # omit for headless simulation
dora run examples/dataflow-mujoco-zenoh.yml

# 4. In a second terminal, start ARP's loopback MCP host
X2_MCP_TOKEN=dev-token mcp-adapter serve --config examples/host.x2.sim.json
```

The MCP host starts **fail-closed** (`latched=true`) and exposes:
- `robot_vendor_discover` — list robot status and permitted verbs
- `robot_vendor_state` — read streamed state, latch status, and heartbeat age
- `robot_vendor_rearm` — verify `robot.heartbeat` and clear the gateway software latch
- `robot_vendor_invoke` — invoke any permitted advertised verb (`set_action`, `planning_move`, `set_hand`, `get_hand`, `light.set`, `audio.tts`, `bms.get_state`, `diagnostics.ping`, ...)
- `robot_vendor_estop` — bypass rate limits, re-latch immediately, and send `robot.estop` + `robot.release_control`

## Standalone Modes

```bash
# Pure Dora standalone dataflow (offline fake ROS)
X2_FAKE_ROS=1 dora run examples/dataflow-standalone.yml

# Mode C: direct Python client without Dora
python examples/client_only.py
```

## Configuration

| Env var | Default | Description |
| --- | --- | --- |
| `ROBOT_ID` | *(required)* | Instance ID used for `target` routing per SPEC-V1 §6.1. |
| `INPUT_SOURCE_NAME` | `arp-x2-bridge` | Name registered via `SetMcInputSource(ADD)`. |
| `INPUT_SOURCE_PRIORITY` | `50` | Motion-control arbitration priority (vendor recommends 20–100). |
| `INPUT_SOURCE_TIMEOUT_MS` | `2000` | Input-source arbitration timeout in milliseconds. |
| `HEARTBEAT_TIMEOUT_MS` | `1000` | Deadman watchdog timeout in milliseconds (`0` disables). |
| `ROS_DOMAIN_ID` | `0` | ROS 2 DDS domain ID for real X2 hardware. |
| `X2_MUJOCO_SIM` | `0` | Set `1` to enable `MujocoX2Transport`. |
| `X2_MUJOCO_SCENE` | *(empty)* | Path to `AgibotTech/agibot_x2_urdf` `scene.xml` when `X2_MUJOCO_SIM=1`. |
| `X2_MUJOCO_VIEWER` | `0` | Set `1` to open the interactive 3D MuJoCo viewer. |
| `X2_FAKE_ROS` | `0` | Set `1` to use the offline in-memory `FakeRclpyClient`. |

## Testing

```bash
# Offline unit suite (111+ tests, zero hardware or MuJoCo assets required)
pytest tests/

# Including MuJoCo physics + 3-process Dora/Zenoh/MCP E2E tests
X2_MUJOCO_SCENE=/tmp/agibot_x2_urdf/X2_URDF-v1.4.0/scene.xml pytest tests/ -v
```

## License

Apache License 2.0 — see [LICENSE](LICENSE).
