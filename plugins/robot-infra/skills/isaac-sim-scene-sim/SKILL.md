---
name: isaac-sim-scene-sim
description: >-
  Build, iterate, and QA Isaac Sim 6.x (Kit 110) scenes, physics, URDF/MJCF/USD import,
  headless rendering, and live python_server workflows in the robot-infra Pod. Covers
  SimulationApp startup, PhysX/Newton PhysicsScene, DomeLight+DistantLight, RayTracedLighting
  with ACES tonemapping, SIGALRM close guard, and remote viewport capture.
  中文觸發: 建立 Isaac Sim 場景、匯入機器人 URDF/USD、物理模擬、無頭渲染、遠端截圖、模擬腳本驗證.
  Not for perception/SDG/navigation/manipulation (use isaac-sim-autonomy-sdg) or live ROS 2 ops
  (use ros2-isaac-bridge-ops).
---

# Isaac Sim Scene & Simulation

Prerequisites and Pod environment invariants are in
[robot-infra-v6-env.md](../robot-infra-orchestrator/references/robot-infra-v6-env.md) and
[troubleshooting-qa.md](../robot-infra-troubleshooting/references/troubleshooting-qa.md).

## 1. Preflight

Run preflight before any Isaac Sim work:

```bash
python3 ../robot-infra-orchestrator/scripts/env_preflight.py --pretty
```

Resolve every `error` first (missing `+gfx` MIG slice, no NVIDIA Vulkan ICD, full `/dev/shm`).
Check `isaac-assets-rox` at `/opt/isaac-assets` (`ISAACSIM_ASSET_ROOT`, legacy fallback `/opt/isaac-sim-assets`); in air-gap, never use
`s3://` or `omniverse://`. Keep `SELKIES_ENABLE_INTERPOSERS=false` (`libnvidia-ngx` SIGSEGV guard).
For ROS 2, set `ISAAC_ENABLE_ROS2_BRIDGE=1` (strips `/opt/ros/*` from `LD_LIBRARY_PATH`/`AMENT_PREFIX_PATH`
while keeping `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` and
`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`).

## 2. Build in Verified Increments

Follow: **assets -> physics -> sensors/bridge -> render**. Verify each stage alone before combining.

| Stage | Done when | Reference |
|---|---|---|
| API & App | `SimulationApp` first, `isaacsim.*` only, `--portable-root` | [isaac-sim-kit110-api.md](./references/isaac-sim-kit110-api.md) |
| USD & Physics | `PhysicsScene` exists, robot holds pose 200 frames, finite velocities | [usd-urdf-physics.md](./references/usd-urdf-physics.md) |
| Render & QA | `DomeLight` + `DistantLight`, `RayTracedLighting` + ACES `op=4`, warm-up done | [rendering-headless-qa.md](./references/rendering-headless-qa.md) |

Template (read, copy, adapt; do not edit in place):
- [standalone_ros2_sim.py](./examples/standalone_ros2_sim.py): RO-PVC-safe standalone with
  `PhysicsScene`, lights, play-gated `/clock`, optional frame capture, and `SIGALRM` close guard.

## 3. Live Iteration (`python_server`)

Start Isaac Sim once with `isaacsim.code_editor.python_server` enabled and iterate via
[isaac_remote_client.py](./scripts/isaac_remote_client.py) (loopback `127.0.0.1:8226` only):

```bash
launch-isaac-sim --headless --enable isaacsim.code_editor.python_server
python3 ./scripts/isaac_remote_client.py health
python3 ./scripts/isaac_remote_client.py open-stage --usd /path/to/scene.usd
python3 ./scripts/isaac_remote_client.py eval --file my_scene.py
python3 ./scripts/isaac_remote_client.py stage-info
python3 ./scripts/isaac_remote_client.py prim-info --prim /World/Robot
python3 ./scripts/isaac_remote_client.py sim-control --action play
python3 ./scripts/isaac_remote_client.py screenshot --out "$HOME/isaac_outputs/frame.png"
python3 ./scripts/isaac_remote_client.py console-log --lines 50
```

- If `health` fails, report workflow validation blocked; do not silently fall back to repeated cold
  `SimulationApp` launches.
- After a crashed snippet the server can wedge; restart Isaac Sim.
- Finish with a standalone script run via `launch-isaac-sim --python` for handoff.
- For production sim-to-real fidelity (TGS PhysX `dt <= 1/240s`, actuated fingers, inter-arm clearance, domain randomization), verify against [sim-to-real-production-checklist.md](../bob-cad-physics/references/sim-to-real-production-checklist.md) and `bob_physics_gate.py --check-sim2real`.

## 4. QA Gate & Handoff

```bash
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --script my_sim.py
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --image "$HOME/isaac_outputs/frame.png"
```

Inspect rendered frames yourself (first, middle, last for video). Reject black frames, missing
assets, occluded subjects, and warm-up artifacts. Report verification level (L0-L3) and any
unexecuted steps.
