---
name: robot-infra-orchestrator
description: >-
  Entry-point orchestrator for Fritingo/robot-infra multi-tenant air-gap minimal Pods
  (Isaac Sim 6.2 Kit 110, ROS 2 Jazzy FastDDS/MoveIt 2/Rootless Docker, Blender 4.5 + MCP).
  Use for Pod environment preflight, routing tasks across Blender/Isaac/ROS skills, and
  running L0-L6 static and runtime QA gates.
  (環境預檢、任務路由、Isaac Sim 6.2 / ROS 2 / Blender 整合與驗證閘門)
---

# Robot-Infra Orchestrator (Multi-Tenant Air-Gap `minimal`)

Start here when working inside a `fritingo/robot-infra:minimal` Pod or authoring Isaac Sim 6.2 / ROS 2 Jazzy / MoveIt 2 / Blender 4.5 deliverables.

## 1. Preflight First (L0)

Run the read-only preflight before launching Isaac Sim, Blender MCP, `mig-podman`, or ROS 2 nodes:

```bash
python3 scripts/env_preflight.py --pretty
```

Check `issues` and `next_actions`:
- **GPU / Vulkan**: Requires a `+gfx` MIG slice and `NVIDIA_DRIVER_CAPABILITIES=all`.
- **Storage**: `/opt/isaac-sim` and `/opt/isaac-sim-assets` are read-only PVCs.
- **ROS 2 FastDDS**: Default `rmw_fastrtps_cpp` with `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` and `/etc/ros/fastdds-localhost.xml` (127.0.0.1 UDPv4-only, no SHM).
- **Air-Gap & Display**: `automountServiceAccountToken: false` (no k8s SA token), `SELKIES_ENABLE_INTERPOSERS=false` (no Selkies `LD_PRELOAD` interposers), `DOCKER_HOST=unix:///run/user/$(id -u)/podman.sock`.
- **Ports**: `8226` (`isaac_remote`), `9876` (`blender_mcp`), `8080` (`selkies`), `2222`/`2223` (`ssh`/`ssh_ws`), `3389`/`3390` (`xrdp`/`xrdp_ws`).

See [references/robot-infra-v6-env.md](references/robot-infra-v6-env.md) for full `minimal` Pod environment variables, `mig-podman`, and launcher details.

## 2. Route to the Right Skill

| Task Domain | Target Skill |
| :--- | :--- |
| Blender 4.5 modeling, `blender-mcp-launch`, `COL_Collision`, QA gate, USD export | [blender-mcp-usd](../blender-mcp-usd/SKILL.md) |
| Isaac Sim 6.2 scene, URDF/MJCF, physics, sensors, rendering | [isaac-sim-scene-sim](../isaac-sim-scene-sim/SKILL.md) |
| Navigation, manipulation/IK, Replicator SDG, action/event data | [isaac-sim-autonomy-sdg](../isaac-sim-autonomy-sdg/SKILL.md) |
| ROS 2 Jazzy, FastDDS (`fastdds-localhost.xml`), MoveIt 2, `mig-podman`, Isaac ROS 2 bridge | [ros2-isaac-bridge-ops](../ros2-isaac-bridge-ops/SKILL.md) |
| MIG/Vulkan errors, Kit hangs, FastDDS/Selkies/air-gap, Blender-MCP issues | [robot-infra-troubleshooting](../robot-infra-troubleshooting/SKILL.md) |

For mapping upstream NVIDIA Isaac Sim 6.2 (`release/6.2` 44 skills vs `main` 42 public skills) to this plugin, see [references/isaac-sim-6.2-skill-map.md](references/isaac-sim-6.2-skill-map.md). For composable GPU motion planning, route to `curobo-podman-motion` (via `robot-curobo` when merged).

## 3. Static & Runtime Verification Gate (L0–L6)

Run `validate_isaac_ros.py` before claiming any script, ROS 2 workspace, Blender script, rendered frame, or plugin edit is ready:

```bash
python3 scripts/validate_isaac_ros.py --script my_sim.py --strict
python3 scripts/validate_isaac_ros.py --blender-script my_export.py --strict
python3 scripts/validate_isaac_ros.py --ros-ws ~/ros2_ws --image frame.png
```

**Verification Levels**:
- **L0–L1**: Static AST, ROS 2 `package.xml` / `setup.py` / launch executable checks, Blender `COL_Collision` / USD export checks, and PNG black-frame checks (`validate_isaac_ros.py`).
- **L2**: Dry-run / headless boot (`ISAAC_DRY_RUN=1 launch-isaac-sim --headless`).
- **L3**: Live ROS 2 topic/QoS/clock checks (`ros2 topic list`, `ros2 topic hz /clock`).
- **L4**: Rendered frame / sensor output inspection.
- **L5–L6**: Closed-loop autonomy, MoveIt 2, or hardware execution (with explicit speed/safety bounds).

## SSOT Contract & Delivery Gate (v3.1.0)
- Share `spec/robot_spec.yaml` + `spec/scenario_targets.yaml` across Blender, URDF, Isaac Sim, and MoveIt 2 (never duplicate target coordinates).
- Run `validate_isaac_ros.py --report <doc.md> --image-mode render|ui --strict` before committing.
