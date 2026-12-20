---
name: robot-infra-troubleshooting
description: >-
  Diagnose and fix failures in Fritingo/robot-infra v3.0 multi-tenant air-gap Pods:
  MIG +gfx / Vulkan errors, B3 + NAS 7-mount storage & --portable-root issues, Isaac Sim 6.2
  Kit 110 hangs/crashes, ROS 2 Jazzy FastDDS (SUBNET + fastdds-localhost.xml / shm) & /clock/QoS,
  Selkies XFCE4 X11 HTTP-only / dynamic XRDP TLS / SSH_PORT, mig-podman, and Blender-MCP (9876).
  (除錯、MIG/Vulkan、B3+NAS、Kit 卡死、FastDDS/Selkies/XRDP/air-gap、mig-podman、Blender-MCP)
---

# Robot-Infra Troubleshooting (v3.0 Multi-Tenant Air-Gap)

Use this skill when preflight, Isaac Sim 6.2, ROS 2 Jazzy / MoveIt 2, `mig-podman`, Selkies/XRDP/SSH, or Blender-MCP fails.

## 1. Triage Order

1. Run [env_preflight.py](../robot-infra-orchestrator/scripts/env_preflight.py) (or `scripts/smoke-test-tenant.sh`) to capture fixed `dev` (UID 1000), GPU/Vulkan, B3 + NAS mounts, `/dev/shm`, FastDDS, `podman.sock`, dynamic XRDP TLS, Selkies interposers, and port (`8226`, `9876`, `8080`, `2222`/`2223`, `3389`/`3390`) state.
2. Match the symptom in [references/troubleshooting-qa.md](references/troubleshooting-qa.md).
3. After fixing, re-run [validate_isaac_ros.py](../robot-infra-orchestrator/scripts/validate_isaac_ros.py) or `env_preflight.py` to confirm.

## 2. Quick Fixes by Subsystem

| Subsystem | Symptom | Immediate Action |
| :--- | :--- | :--- |
| **MIG / Vulkan** | `vulkaninfo` lacks NVIDIA | Request a `+gfx` MIG profile with `NVIDIA_DRIVER_CAPABILITIES=all`. |
| **B3 + NAS / ROX** | `PermissionError` in `/opt/isaac-*` or `/opt/robot-skills`, or cache wiped | Keep ROX PVCs read-only; use `launch-isaac-sim` (`--portable-root $ISAAC_KIT_PORTABLE_ROOT`). `/home/dev/.local/share/containers` (`60Gi`) defaults to persistent `robot-local-path` local NVMe PVC (or legacy B3 `emptyDir`; never NFS); `/home/dev/.cache` (`10Gi`) is STILL ephemeral `emptyDir` — store persistent JIT caches in `/home/dev/.local/curobo_cache/{warp,curobo}` and reclaim layers with `podman-prune-safe`. |
| **Kit 110 Hang** | Stale `/dev/shm/carb-*` or freeze | Stop Kit (`pgrep -af kit/kit`), clean your own `/dev/shm/carb-*` (4Gi Memory `emptyDir`). |
| **Selkies / XRDP / SSH** | Kit/Blender crash, TLS or port issue | XFCE4 X11 HTTP-only: `SELKIES_ENABLE_HTTPS=false`, `SELKIES_ENABLE_INTERPOSERS=false` (no Selkies `LD_PRELOAD`), auto `SELKIES_WEBRTC_PUBLIC_IP` (`status.hostIP` when `udpMuxPort > 0`). Dynamic XRDP key `/run/user/1000/xrdp/key.pem` (`0600`); SSH on `${SSH_PORT:-2222}` preserves `RMW_IMPLEMENTATION` and `/home/dev/.ssh/host_keys`. |
| **ROS 2 FastDDS** | No discovery / SHM / multicast error | Use `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` + `/etc/ros/fastdds-localhost.xml` (127.0.0.1 UDPv4-only, no SHM). `ROS_FASTDDS_PROFILE=shm` works for outer same-Pod nodes only; outer↔inner `mig-podman` MUST keep `fastdds-localhost.xml`. |
| **Rootless Podman** | `docker`/`mig-podman` socket, NFS, or `compose` error | Verify `DOCKER_HOST=unix:///run/user/1000/podman.sock`, `overlay` on `/home/dev/.local/share/containers` (60Gi `robot-local-path` PVC default or legacy B3 `emptyDir`, never NFS, `vfs` fallback), `robot-registries-conf`, `--user 0:0`, `--shm-size=2g`; under `mountTun: false`, use `network_mode: host` in `docker compose`. |
| **GPU / Monitoring** | GPU idle / VRAM / quota unclear | Check `tenant-gpu-status` and read-only Prometheus/Grafana (`monitoring/prometheus-alerts.yaml`, `grafana-gpu-fleet.json` using `DCGM_FI_DEV_GPU_UTIL` / `DCGM_FI_DEV_FB_USED` / `DCGM_FI_DEV_FB_FREE`); v3.0 has zero RBAC and no auto-reclaim CronJob. |
| **Air-Gap / K8s** | SA token mounted / egress blocked | Ensure `automountServiceAccountToken: false`, zero-interference `NetworkPolicy` (`part-of: robot-infra` + `component: tenant`), and local `/opt/isaac-assets`, never `s3://` or `omniverse://`. |
| **Blender-MCP** | Port `9876` closed / missing collision | Start with `blender-mcp-launch`; ensure `COL_Collision` proxy + `transform_apply` before `usd_export`. |
