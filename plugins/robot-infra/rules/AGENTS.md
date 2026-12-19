# Robot-Infra v3.0 Multi-Tenant Air-Gap Pod Rules

Non-negotiable invariants for Fritingo/robot-infra **v3.0.0** (`fritingo/robot-infra:v3.0.0` / `:minimal`, 100 tenants / 4 dedicated GPU nodes `workload=robot-gpu` / 5 team Namespaces `robot-team-a`..`e`, ROS 2 Jazzy + MoveIt 2 + Isaac Sim 6.2 / Kit 110 + Blender 4.5).

## 1. Air-Gap, HTTP-Only & Zero-RBAC Multi-Tenant Isolation
- **Single-Container, Zero Sidecars, Dual Zero-Loop Charts**: Deployed via `charts/robot-platform` (team layer) + `charts/robot-workspace` (per-tenant layer) rendered from `fleet/{teams.yaml,tenants.csv}` (`scripts/render-fleet.sh` + `scripts/verify-deploy.sh`). Strictly **zero Cluster-Scoped resources** and **zero RBAC** (`automountServiceAccountToken: false`).
- **Zero-Interference `NetworkPolicy`**: Hard-locks `podSelector` to `app.kubernetes.io/part-of: robot-infra` + `app.kubernetes.io/component: tenant` (never empty `podSelector: {}`).
- **Fixed Account & Least-Privilege Runtime**: Fixed `dev` user (`UID/GID 1000`, `/home/dev`, `fsGroupChangePolicy: OnRootMismatch`, `privileged: false`, 6 minimal caps, `podman-rootless-seccomp.json`). Dynamic XRDP TLS at `/run/user/1000/xrdp/key.pem` (`0600`, no static `/etc/xrdp/key.pem`); SSH on `${SSH_PORT:-2222}` with host keys persisted in `/home/dev/.ssh/host_keys`.
- **XFCE4 X11 HTTP-Only Display & Read-Only Monitoring**: Selkies runs XFCE4 X11 only with `SELKIES_ENABLE_HTTPS=false` (WebSockets `jpeg` fallback / WebRTC `udpMuxPort` `59001–59100`) and `SELKIES_ENABLE_INTERPOSERS=false`. Monitoring is read-only Prometheus + Grafana (`monitoring/prometheus-alerts.yaml`, `grafana-gpu-fleet.json`); no auto-reclaim CronJob. Build parallelism capped at `CMAKE_BUILD_PARALLEL_LEVEL=4`.

## 2. ROS 2 Jazzy & FastDDS Defaults
- **Default & Mandatory Outer↔Inner Profile**: `rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`, `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` (strict `127.0.0.1` UDPv4-only **WITHOUT SHM**), `ROS_DOMAIN_ID=0`. Never use legacy `LOCALHOST` or `/etc/ros/fastdds.xml`, and never enable multicast on Pod NICs.
- **Outer-Pod-Only SHM Opt-In**: `ROS_FASTDDS_PROFILE=shm` switches same-Pod outer nodes to `/etc/ros/fastdds-shm.xml` (64MB Zero-Copy SHM + UDPv4); outer↔inner `mig-podman` **MUST** keep `/etc/ros/fastdds-localhost.xml` unless `MIG_PODMAN_SHARE_IPC=1`.
- **ROS 2 Engineering Contract (L0–L6)**: Never claim what was not run. Progress strictly through L0–L1 (static `validate_isaac_ros.py` / `colcon` / `package.xml`), L2 (headless dry-run), L3 (live ROS 2 graph), L4 (sensor/render check), L5–L6 (closed-loop autonomy/hardware).

## 3. B3 + NAS NFS 7-Mount Storage & Isaac Sim 6.2 (Kit 110)
- **Persistent NAS vs Ephemeral B3 `emptyDir`**: `/home/dev` (`40Gi` RWO NAS) persists user code & `~/.ssh/host_keys`. Shared NAS ROX PVCs `/opt/isaac-assets` (`isaac-assets-rox`), `/opt/robot-skills` (`robot-skills-rox`), and optional `/opt/isaac-sim` are **read-only** — never write into them or hardcode `s3://`/`omniverse://` URLs. Node-local `emptyDir` mounts `/home/dev/.local/share/containers` (`60Gi`, Podman `overlay`), `/home/dev/.cache` (`10Gi`, **ephemeral — wiped on Pod restart**), `/tmp` (`8Gi`), plus Memory `tmpfs` `/dev/shm` (`4Gi`) and `/run/user/1000` (`1Gi`). Store persistent Warp/cuRobo JIT caches in `/home/dev/.local/curobo_cache/{warp,curobo}` (NAS) or set `WARP_CACHE_DIR`/`CUROBO_CACHE_DIR`.
- **Launchers & Kit 110**: Always use `launch-isaac-sim` (`--portable-root $ISAAC_KIT_PORTABLE_ROOT`, writable `/home/dev/.isaac-sim-6.2`, offline `ISAACSIM_ASSET_ROOT=/opt/isaac-assets`). Use `isaacsim.*` only (never deprecated `omni.isaac.*`). Call `SimulationApp({"headless": ..., "width": ..., "height": ...})` **before** importing any `isaacsim.*` or `omni.*` modules.

## 4. Rootless Podman (`mig-podman`) & Air-Gap Registry
- **Containers**: Use `mig-podman` (`DOCKER_HOST=unix:///run/user/1000/podman.sock`, `overlay` `graphroot` on 60Gi B3 `emptyDir` with `vfs` fallback, `--user 0:0`, `--shm-size=2g`, GPU passthrough, shared `ConfigMap/robot-registries-conf` at `/etc/containers/registries.conf`). Under default `mountTun: false`, use `--network=host` / `network_mode: host` in `docker compose`; reclaim space with `podman-prune-safe`.

## 5. Blender 4.5 + MCP + USD QA Gate
- **Blender MCP**: Launch via `blender-mcp-launch` (`127.0.0.1:9876`, `mcp-for-blender`).
- **USD Export & Collision**: Meters (`scale_length = 1.0`), apply transforms before `bpy.ops.wm.usd_export`, keep `export_materials=True`, and include `COL_Collision` / collision proxy meshes + QA gate before Isaac Sim import.
