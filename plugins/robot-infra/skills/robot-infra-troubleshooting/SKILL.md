---
name: robot-infra-troubleshooting
description: >-
  Diagnose and fix failures in Fritingo/robot-infra multi-tenant air-gap minimal Pods:
  MIG +gfx / Vulkan errors, read-only PVC & --portable-root issues, Isaac Sim 6.2 Kit 110
  hangs/crashes, ROS 2 Jazzy FastDDS (SUBNET + fastdds-localhost.xml) & /clock/QoS mismatches,
  Selkies interposers, mig-podman / podman.sock, and Blender-MCP (port 9876) USD export issues.
  (除錯、MIG/Vulkan、Kit 卡死、FastDDS/Selkies/air-gap、mig-podman、Blender-MCP 異常)
---

# Robot-Infra Troubleshooting (`minimal` Multi-Tenant Air-Gap)

Use this skill when preflight, Isaac Sim 6.2, ROS 2 Jazzy / MoveIt 2, `mig-podman`, Selkies, or Blender-MCP fails.

## 1. Triage Order

1. Run [env_preflight.py](../robot-infra-orchestrator/scripts/env_preflight.py) to capture GPU/Vulkan, PVC, `/dev/shm`, FastDDS, `podman.sock`, Selkies interposers, and port (`8226`, `9876`, `8080`, `2222`, `2223`, `3389`, `3390`) state.
2. Match the symptom in [references/troubleshooting-qa.md](references/troubleshooting-qa.md).
3. After fixing, re-run [validate_isaac_ros.py](../robot-infra-orchestrator/scripts/validate_isaac_ros.py) or `env_preflight.py` to confirm.

## 2. Quick Fixes by Subsystem

| Subsystem | Symptom | Immediate Action |
| :--- | :--- | :--- |
| **MIG / Vulkan** | `vulkaninfo` lacks NVIDIA | Request a `+gfx` MIG profile with `NVIDIA_DRIVER_CAPABILITIES=all`. |
| **RO PVC** | `PermissionError` in `/opt/isaac-sim` | Use `launch-isaac-sim` or pass `--portable-root $ISAAC_KIT_PORTABLE_ROOT` (override `ISAAC_CACHE_ROOT`, `ISAAC_KIT_PORTABLE_ROOT`, `ISAAC_XDG_ROOT` as needed). |
| **Kit 110 Hang** | Stale `/dev/shm/carb-*` or freeze | Stop Kit (`pgrep -af kit/kit`), clean your own `/dev/shm/carb-*`. |
| **Selkies** | Kit/Blender crash with `LD_PRELOAD` | Set `SELKIES_ENABLE_INTERPOSERS=false` and unset Selkies `LD_PRELOAD`. |
| **ROS 2 FastDDS** | No discovery / SHM / multicast error | Use `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` + `/etc/ros/fastdds-localhost.xml` (127.0.0.1 UDPv4-only, no SHM). `ROS_FASTDDS_PROFILE=shm` works for outer same-Pod nodes only; outer↔inner `mig-podman` MUST keep `fastdds-localhost.xml`. |
| **Rootless Podman** | `docker`/`mig-podman` socket or `compose` error | Verify `DOCKER_HOST=unix:///run/user/$(id -u)/podman.sock`, `--user 0:0`, `--shm-size=2g`, `vfs` fallback, multi-arch `LIB_DIR`/`XAUTHORITY` auto-detection; under `mountTun: false`, use `network_mode: host` in `docker compose` (or set `mountTun: true`). |
| **GPU / Idle Reclaim** | Pod evicted or GPU quota unclear | Check `tenant-gpu-status`; `idleReclaim` CronJob reclaims idle tenant Pods. |
| **Air-Gap / K8s** | SA token mounted / egress blocked | Ensure `automountServiceAccountToken: false`; use local PVC assets, never `s3://` or `omniverse://`. |
| **Blender-MCP** | Port `9876` closed / missing collision | Start with `blender-mcp-launch`; ensure `COL_Collision` proxy + `transform_apply` before `usd_export`. |
