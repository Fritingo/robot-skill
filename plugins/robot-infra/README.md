# Robot-Infra (Isaac Sim 6.2 · ROS 2 · Blender)

Unified Antigravity plugin (`v3.7.0`) for **Fritingo/robot-infra v3.0.0** (`registry.internal:5000/robot-infra/workspace:3.0.0`, Docker Hub `fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`) — 100-tenant Air-Gap HTTP-only Kubernetes GPU desktop platform (4 GPU nodes, 5 team Namespaces, fixed `dev` UID 1000, XFCE4 X11 + WebRTC `status.hostIP`, dual-mode Podman container storage [`robot-local-path` local NVMe PVC default via `rancher/local-path-provisioner:v0.0.39` + `busybox:1.38-musl` vs optional legacy B3 `emptyDir`], dual zero-loop Helm charts `robot-platform` + `robot-workspace`, read-only Prometheus/Grafana DCGM monitoring).

## Ecosystem Compatibility & Air-Gap Images

| Repository | Version | Images / Tags |
| :--- | :---: | :--- |
| `Fritingo/robot-infra` | `v3.0.0` | Core: `registry.internal:5000/robot-infra/workspace:3.0.0` (`fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`); PVC-mode only: `rancher/local-path-provisioner:v0.0.39`, `library/busybox:1.38-musl` (not needed in `emptyDir` mode) |
| `Fritingo/robot-skill` | `v3.7.0` | Offline bundle: `fritingo/robot-skill:v3`, `:v3.7.0`, `:latest` (base `busybox:1.38-musl`) |
| `Fritingo/robot-curobo` | `v1.2.0` | Offline bundle: `fritingo/robot-curobo:v1`, `:v1.2.0`, `:latest`; inner runtime image: `localhost/robot-curobo:v2-jazzy` (`registry.internal:5000/robot-curobo:v2-jazzy`) |

Optional in-Pod smoke/inner images: `ubuntu:24.04` (`SMOKE_GPU_IMAGE`), `busybox:1.38-musl` (`SMOKE_COMPOSE_IMAGE`, unified with local-path helper replacing `alpine:3.20`), `ros:jazzy-ros-base` (`SMOKE_ROS_IMAGE` / `Dockerfile.curobo` `BASE_IMAGE`). See `robot-infra/doc/01-production-deploy.md` for full build/mirror instructions.

## Skills

| Skill | Purpose |
| :--- | :--- |
| [robot-infra-orchestrator](skills/robot-infra-orchestrator/SKILL.md) | Pod preflight (B3 + NAS, dynamic XRDP TLS, FastDDS), task routing, and L0–L6 verification gate |
| [blender-mcp-usd](skills/blender-mcp-usd/SKILL.md) | Blender 4.5 + MCP (`127.0.0.1:9876`) + `COL_Collision` / QA gate + USD export |
| [bob-cad-physics](skills/bob-cad-physics/SKILL.md) | Bob v1.0.3 CAD/physics, FDM printability + cavity probe + `ManipulationAssetBundle`, Hardware-Last co-design & ChArUco/CAE gates (`v3.7.0`) |
| [isaac-sim-scene-sim](skills/isaac-sim-scene-sim/SKILL.md) | Isaac Sim 6.2 (Kit 110) scene composition, URDF/MJCF, physics, sensors, rendering |
| [isaac-sim-autonomy-sdg](skills/isaac-sim-autonomy-sdg/SKILL.md) | Navigation, manipulation/IK, Replicator SDG, and action/event data |
| [ros2-isaac-bridge-ops](skills/ros2-isaac-bridge-ops/SKILL.md) | ROS 2 Jazzy, FastDDS (`fastdds-localhost.xml` / `fastdds-shm.xml`), MoveIt 2, `mig-podman`, Isaac ROS 2 bridge |
| [robot-infra-troubleshooting](skills/robot-infra-troubleshooting/SKILL.md) | Diagnostics for MIG/Vulkan, B3 + NAS storage, Kit hangs, FastDDS/Selkies/XRDP/air-gap, and Blender-MCP |

## Quick Checks

```bash
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/env_preflight.py --pretty
python3 plugins/robot-infra/skills/robot-infra-orchestrator/scripts/validate_isaac_ros.py --plugin-dir plugins/robot-infra --strict
```
