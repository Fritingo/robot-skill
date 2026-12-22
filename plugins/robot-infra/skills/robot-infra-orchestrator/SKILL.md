---
name: robot-infra-orchestrator
description: >-
  Entry-point orchestrator for Fritingo/robot-infra v3.0 multi-tenant air-gap Pods
  (100 tenants, 4 GPU nodes, 5 team Namespaces, fixed dev UID 1000, B3 + NAS 7-mount,
  Isaac Sim 6.2 Kit 110, ROS 2 Jazzy FastDDS/MoveIt 2/Rootless Podman, Blender 4.5 + MCP).
  Use for Pod environment preflight, routing tasks across Blender/Isaac/ROS skills, and
  running L0-L6 static and runtime QA gates.
  (環境預檢、任務路由、Isaac Sim 6.2 / ROS 2 / Blender 整合與驗證閘門)
---

# Robot-Infra Orchestrator (v3.0 Multi-Tenant Air-Gap)

Start here when working inside a `fritingo/robot-infra:v3.0.0` (`:minimal`) Pod or authoring Isaac Sim 6.2 / ROS 2 Jazzy / MoveIt 2 / Blender 4.5 deliverables.

## 1. Preflight First (L0)

Run the read-only preflight before launching Isaac Sim, Blender MCP, `mig-podman`, or ROS 2 nodes:

```bash
python3 scripts/env_preflight.py --pretty
```

Check `issues` and `next_actions`:
- **GPU / Vulkan**: Requires a `+gfx` MIG slice and `NVIDIA_DRIVER_CAPABILITIES=all`.
- **B3 + NAS 7-Mount Storage (Dual-Mode Podman)**: Persistent NAS `/home/dev` (`40Gi`), shared ROX `/opt/isaac-assets` & `/opt/robot-skills` (plus optional `/opt/isaac-sim` ROX); `/home/dev/.local/share/containers` (`60Gi` `overlay`) defaults to **`robot-local-path` local NVMe PVC** (survives Pod restarts on the same GPU node; optional legacy B3 `emptyDir` via `--containers-mode emptyDir`; **never NFS**); ephemeral `emptyDir` `/home/dev/.cache` (`10Gi`, wiped on Pod restart — keep persistent Warp/cuRobo JIT caches in `/home/dev/.local/curobo_cache/{warp,curobo}`) & `/tmp` (`8Gi`); Memory `/dev/shm` (`4Gi`) & `/run/user/1000` (`1Gi`).
- **ROS 2 FastDDS**: Default `rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `/etc/ros/fastdds-localhost.xml` (`127.0.0.1` UDPv4-only, no SHM). Outer-Pod-only opt-in `ROS_FASTDDS_PROFILE=shm` (`/etc/ros/fastdds-shm.xml`); outer↔inner `mig-podman` MUST keep `fastdds-localhost.xml`.
- **Air-Gap & XFCE4 X11 Display**: Fixed `dev` (UID `1000`), `automountServiceAccountToken: false`, zero RBAC / zero DaemonSet / zero Cluster-Scoped in `charts/` & `deploy/` (`charts/robot-platform` + `charts/robot-workspace`; optional one-time `infra/local-path-gpu/` only for PVC mode), `SELKIES_ENABLE_HTTPS=false`, `SELKIES_ENABLE_INTERPOSERS=false`, auto `SELKIES_WEBRTC_PUBLIC_IP` (`status.hostIP`), dynamic `/run/user/1000/xrdp/key.pem` (`0600`), `/home/dev/.ssh/host_keys`, `robot-registries-conf`, `DOCKER_HOST=unix:///run/user/1000/podman.sock`.
- **Ports**: `8226` (`isaac_remote`), `9876` (`blender_mcp`), `8080` (`selkies`, WebRTC UDP `59001–59100`), `${SSH_PORT:-2222}`/`2223` (`ssh`/`ssh_ws`), `3389`/`3390` (`xrdp`/`rdp_ws`).

See [references/robot-infra-v6-env.md](references/robot-infra-v6-env.md) for full v3.0 Pod environment variables, `fleet/` + `verify-deploy.sh`, `mig-podman`, and launcher details.

## 2. Route to the Right Skill

| Task Domain | Target Skill |
| :--- | :--- |
| Blender 4.5 modeling, `blender-mcp-launch`, `COL_Collision`, QA gate, USD export | [blender-mcp-usd](../blender-mcp-usd/SKILL.md) |
| Parametric Bob `.pipe` CAD, watertight/genus/bbox QA gate, inertial math, FK(q) kinematics check | [bob-cad-physics](../bob-cad-physics/SKILL.md) |
| Isaac Sim 6.2 scene, URDF/MJCF, physics, sensors, rendering | [isaac-sim-scene-sim](../isaac-sim-scene-sim/SKILL.md) |
| Navigation, manipulation/IK, Replicator SDG, action/event data | [isaac-sim-autonomy-sdg](../isaac-sim-autonomy-sdg/SKILL.md) |
| ROS 2 Jazzy, FastDDS (`fastdds-localhost.xml`), MoveIt 2, `mig-podman`, Isaac ROS 2 bridge | [ros2-isaac-bridge-ops](../ros2-isaac-bridge-ops/SKILL.md) |
| MIG/Vulkan errors, B3 + NAS caches, Kit hangs, FastDDS/Selkies/XRDP/air-gap, Blender-MCP | [robot-infra-troubleshooting](../robot-infra-troubleshooting/SKILL.md) |

For mapping upstream NVIDIA Isaac Sim 6.2 (`release/6.2` 44 skills vs `main` 42 public skills) to this plugin, see [references/isaac-sim-6.2-skill-map.md](references/isaac-sim-6.2-skill-map.md). For composable GPU motion planning, route to `curobo-podman-motion` (`robot-curobo` v1.2.0 when merged; store persistent Warp/cuRobo JIT caches in `/home/dev/.local/curobo_cache/{warp,curobo}`).

## 3. Static & Runtime Verification Gate (L0–L6)

Run `validate_isaac_ros.py` before claiming any script, ROS 2 workspace, Blender script, rendered frame, or plugin edit is ready:

```bash
python3 scripts/validate_isaac_ros.py --script my_sim.py --strict
python3 scripts/validate_isaac_ros.py --blender-script my_export.py --strict
python3 scripts/validate_isaac_ros.py --ros-ws ~/ros2_ws --image frame.png
```

**Verification Levels**:
- **L0–L1**: Static AST, ROS 2 `package.xml` / `setup.py` / launch executable checks, Blender `COL_Collision` / USD export checks, and PNG black-frame checks (`validate_isaac_ros.py`).
- **L2**: Dry-run / headless boot (`ISAAC_DRY_RUN=1 launch-isaac-sim --headless`) and `smoke-test-tenant.sh`.
- **L3**: Live ROS 2 topic/QoS/clock checks (`ros2 topic list`, `ros2 topic hz /clock`).
- **L4**: Rendered frame / sensor output inspection.
- **L5–L6**: Closed-loop autonomy, MoveIt 2, or hardware execution (with explicit speed/safety bounds).

## SSOT Contract & Delivery Gate (v3.3.0)
- Share `spec/robot_spec.yaml` + `spec/scenario_targets.yaml` across Blender, URDF, Isaac Sim, and MoveIt 2 (never duplicate target coordinates).
- Run `validate_isaac_ros.py --report <doc.md> --image-mode render|ui --strict` before committing.
