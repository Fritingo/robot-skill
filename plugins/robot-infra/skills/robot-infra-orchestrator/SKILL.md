---
name: robot-infra-orchestrator
description: >-
  Entry-point orchestrator for Fritingo/robot-infra v6 Dual-Flavor Pods (Isaac Sim 6.2 Kit 110,
  ROS 2 Jazzy FastDDS/CycloneDDS/Zenoh, Blender 4.5 + MCP). Use for Pod environment preflight,
  routing tasks across Blender/Isaac/ROS skills, and running L0-L6 static and runtime QA gates.
  (環境預檢、任務路由、Isaac Sim 6.2 / ROS 2 / Blender 整合與驗證閘門)
---

# Robot-Infra Orchestrator (v6 Dual-Flavor)

Start here when working inside a `robot-infra` v6 Pod or authoring Isaac Sim 6.2 / ROS 2 Jazzy / Blender 4.5 deliverables.

## 1. Preflight First (L0)

Run the read-only preflight before launching Isaac Sim, Blender MCP, or ROS 2 bridges:

```bash
python3 scripts/env_preflight.py --pretty
```

Check `issues` and `next_actions`:
- **GPU / Vulkan**: Requires a `+gfx` MIG slice and `NVIDIA_DRIVER_CAPABILITIES=all`.
- **Storage**: `/opt/isaac-sim` (or `/mnt/shared/isaac-sim-6.2`) and `/opt/isaac-sim-assets` (or `/mnt/shared/isaac-sim-assets`) are read-only PVCs.
- **ROS 2**: Default `rmw_fastrtps_cpp` with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and `/etc/ros/fastdds.xml`.
- **Remote ports**: `127.0.0.1:8226` (`isaac_remote`) and `127.0.0.1:9876` (`blender_mcp`).

See [references/robot-infra-v6-env.md](references/robot-infra-v6-env.md) for full v6 environment variables and launcher details.

## 2. Route to the Right Skill

| Task Domain | Target Skill |
| :--- | :--- |
| Blender 4.5 modeling, `blender-mcp-launch`, USD export | [blender-mcp-usd](../blender-mcp-usd/SKILL.md) |
| Isaac Sim 6.2 scene, URDF/MJCF, physics, sensors, rendering | [isaac-sim-scene-sim](../isaac-sim-scene-sim/SKILL.md) |
| Navigation, manipulation/IK, Replicator SDG, action/event data | [isaac-sim-autonomy-sdg](../isaac-sim-autonomy-sdg/SKILL.md) |
| ROS 2 Jazzy, FastDDS/CycloneDDS/Zenoh, `ros-bridge`, OmniGraph | [ros2-isaac-bridge-ops](../ros2-isaac-bridge-ops/SKILL.md) |
| MIG/Vulkan errors, Kit hangs, DDS/QoS, Blender-MCP issues | [robot-infra-troubleshooting](../robot-infra-troubleshooting/SKILL.md) |

For mapping upstream NVIDIA Isaac Sim 6.2 (`release/6.2`, 44 skills) to this plugin, see [references/isaac-sim-6.2-skill-map.md](references/isaac-sim-6.2-skill-map.md).

## 3. Static & Runtime Verification Gate (L0–L6)

Run `validate_isaac_ros.py` before claiming any script, ROS 2 workspace, Blender script, rendered frame, or plugin edit is ready:

```bash
python3 scripts/validate_isaac_ros.py --script my_sim.py --strict
python3 scripts/validate_isaac_ros.py --blender-script my_export.py --strict
python3 scripts/validate_isaac_ros.py --ros-ws ~/ros2_ws --image frame.png
```

**Verification Levels**:
- **L0–L1**: Static AST, ROS 2 package, Blender USD export, and PNG black-frame checks (`validate_isaac_ros.py`).
- **L2**: Dry-run / headless boot (`ISAAC_DRY_RUN=1 launch-isaac-sim --headless`).
- **L3**: Live ROS 2 topic/QoS/clock checks (`ros2 topic list`, `ros2 topic hz /clock`).
- **L4**: Rendered frame / sensor output inspection.
- **L5–L6**: Closed-loop autonomy or `ros-bridge` hardware execution (with explicit speed/safety bounds).
