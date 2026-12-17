# Robot-Infra `minimal` Multi-Tenant Air-Gap Environment Reference

Ground truth from `/home/dio/Documents/robot-infra` (`SPEC.md`, `config/99-robotics-env.sh`, `config/fastdds-localhost.xml`, `scripts/launch-isaac-sim`, `scripts/mig-podman`, `charts/robot-infra/values.yaml`).

## Image & Multi-Tenant Security
- **Image**: `docker.io/fritingo/robot-infra:minimal` (single-image, zero sidecars).
- **Pod Security**: `automountServiceAccountToken: false` (no `/var/run/secrets/kubernetes.io/serviceaccount/token`), `runAsUser: 1000`, `privileged: false`, optional `NetworkPolicy` default-deny Ingress/Egress.
- **Shared Memory**: `/dev/shm` memory-backed `emptyDir` (`shmSizeLimit: 8Gi` default).

## ROS 2 Jazzy & FastDDS
- `ROS_DISTRO=jazzy`
- `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`
- `RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}`
- `ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}`
- `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`
- `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`
- `/etc/ros/fastdds-localhost.xml` enforces strict `127.0.0.1` UDPv4-only **WITHOUT SHM** (`useBuiltinTransports=false`, 16 MB `sendBufferSize`/`receiveBufferSize`, `65500` `maxMessageSize`). Set `ROS_FASTDDS_PROFILE=shm` to opt into `/etc/ros/fastdds-shm.xml` for outer same-Pod ROS 2 nodes, while outer↔inner `mig-podman` **MUST** keep `/etc/ros/fastdds-localhost.xml` (UDPv4-only without SHM).
- `CMAKE_BUILD_PARALLEL_LEVEL=4`, `MAKEFLAGS=-j4`

## Isaac Sim 6.2 (Kit 110)
- **Install root**: `/opt/isaac-sim` (fallback `/mnt/shared/isaac-sim-6.2`) — read-only PVC.
- **Assets root**: `/opt/isaac-sim-assets` (fallback `/mnt/shared/isaac-sim-assets`) — read-only PVC (`ISAACSIM_ASSET_ROOT`).
- **User root**: `~/.isaac-sim-6.2` (`ISAAC_USER_ROOT`), writable.
- **Cache / Portable / XDG overrides**: `ISAAC_CACHE_ROOT`, `ISAAC_KIT_PORTABLE_ROOT`, and `ISAAC_XDG_ROOT` can be overridden to redirect shader/asset caches, portable Kit root, and XDG state.
- **Launcher**: `launch-isaac-sim` handles `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, `/dev/shm` checks, and headless/GUI flags.
- **Remote Python server**: `127.0.0.1:8226` (`isaacsim.code_editor.python_server`).

## Blender 4.5 + MCP
- **Launcher**: `blender-mcp-launch` starts Blender 4.5 with `mcp-for-blender` listening on `127.0.0.1:9876`.

## Rootless Docker / Podman (`mig-podman`) & Display
- **Container runtime**: `mig-podman` (rootless Podman, `DOCKER_HOST=unix:///run/user/$(id -u)/podman.sock`, `--user 0:0`, `--shm-size=2g`, `overlay` with `vfs` fallback, CDI GPU passthrough, multi-arch `LIB_DIR` & `XAUTHORITY` auto-detection).
- **`docker compose` & `mountTun`**: Under `mountTun: false` (default), rootless `slirp4netns`/`pasta` cannot create `/dev/net/tun` bridge networks, so use `network_mode: host` in `docker compose`; set `mountTun: true` only when bridge networking is explicitly required.
- **GPU & Idle Reclaim**: `tenant-gpu-status` reports per-tenant GPU/MIG allocation; `idleReclaim` CronJob reclaims idle tenant Pods automatically.
- **Display**: Selkies (`8080`, `SELKIES_ENABLE_INTERPOSERS=false` — no Selkies `LD_PRELOAD` interposers), XRDP (`3389` / WS `3390`), SSH (`2222` / WS `2223`), built-in `browser` (Epiphany).
