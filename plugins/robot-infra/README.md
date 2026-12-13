# Robot-Infra (Isaac Sim 6.2 · ROS 2 · Blender)

Unified Antigravity plugin (`v3.0.0`) for **Fritingo/robot-infra** multi-tenant air-gap `minimal` Pods (`docker.io/fritingo/robot-infra:minimal`) on Kubernetes RTX PRO 6000 MIG GPUs.

## Skills

| Skill | Purpose |
| :--- | :--- |
| [robot-infra-orchestrator](skills/robot-infra-orchestrator/SKILL.md) | Pod preflight, task routing, and L0–L6 verification gate |
| [blender-mcp-usd](skills/blender-mcp-usd/SKILL.md) | Blender 4.5 + MCP (`127.0.0.1:9876`) + `COL_Collision` / QA gate + USD export |
| [isaac-sim-scene-sim](skills/isaac-sim-scene-sim/SKILL.md) | Isaac Sim 6.2 (Kit 110) scene composition, URDF/MJCF, physics, sensors, rendering |
| [isaac-sim-autonomy-sdg](skills/isaac-sim-autonomy-sdg/SKILL.md) | Navigation, manipulation/IK, Replicator SDG, and action/event data |
| [ros2-isaac-bridge-ops](skills/ros2-isaac-bridge-ops/SKILL.md) | ROS 2 Jazzy, FastDDS (`fastdds-localhost.xml`), MoveIt 2, `mig-podman`, Isaac ROS 2 bridge |
| [robot-infra-troubleshooting](skills/robot-infra-troubleshooting/SKILL.md) | Diagnostics for MIG/Vulkan, Kit hangs, FastDDS/Selkies/air-gap, and Blender-MCP |

## Quick Checks

```bash
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/env_preflight.py --pretty
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py --plugin-dir plugins/robot-infra --strict
```
