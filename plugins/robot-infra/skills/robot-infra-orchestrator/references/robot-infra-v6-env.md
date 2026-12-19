# Robot-Infra v3.0 Multi-Tenant Air-Gap Environment Reference

Ground truth from `Fritingo/robot-infra` **v3.0.0** (`SPEC.md`, `config/99-robotics-env.sh`, `config/fastdds-localhost.xml`, `config/fastdds-shm.xml`, `config/storage.conf`, `scripts/launch-isaac-sim`, `scripts/mig-podman`, `scripts/render-fleet.sh`, `scripts/verify-deploy.sh`, `scripts/init-gpu-node.sh`, `scripts/smoke-test-tenant.sh`, `charts/robot-platform/`, `charts/robot-workspace/`, `fleet/{teams.yaml,tenants.csv}`).

## Ecosystem Version Matrix
- `Fritingo/robot-infra`: **v3.0.0** (`fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`; internal mirror e.g. `registry.internal:5000/robot-infra/workspace:3.0.0`; dual zero-loop Helm charts `robot-platform` & `robot-workspace` `3.0.0`)
- `Fritingo/robot-skill`: **v3.3.0** (`fritingo/robot-skill:v3`, `:v3.3.0`, `:latest`)
- `Fritingo/robot-curobo`: **v1.2.0** (`fritingo/robot-curobo:v1`, `:v1.2.0`, `:latest`)

## Topology, Security & Zero-RBAC Isolation
- **Scale & Placement**: 100 concurrent tenants across 4 dedicated GPU nodes (`workload=robot-gpu`, ~25–30 tenants/node with `topologySpreadConstraints`) in 5 team Namespaces (`robot-team-a`..`robot-team-e`, 20 tenants/team).
- **Single-Container, Zero Sidecars, Zero RBAC**: Pure Namespace-scoped resources only; **0** `Role`, `RoleBinding`, `ClusterRole`, `ClusterRoleBinding`, `ServiceAccount`, `CRD`, or Global/Cluster NetworkPolicies. Every tenant Pod sets `automountServiceAccountToken: false`.
- **Zero-Interference `NetworkPolicy`**: Hard-locks `spec.podSelector` to `app.kubernetes.io/part-of: robot-infra` + `app.kubernetes.io/component: tenant` (empty `podSelector: {}` is strictly forbidden).
- **Fixed Container Account**: `dev` (UID/GID `1000`, `/home/dev`, `fsGroup: 1000`, `fsGroupChangePolicy: OnRootMismatch`), `privileged: false`, `capabilities.drop: [ALL]` + 6 minimal caps (`SETUID`, `SETGID`, `CHOWN`, `DAC_OVERRIDE`, `FOWNER`, `AUDIT_WRITE`), `podman-rootless-seccomp.json`, optional AppArmor `Localhost/podman-rootless`.

## B3 + NAS NFS 7-Mount Storage Layout
| # | Mount Path | Backing Volume | Size / Mode | Persistence |
| :---: | :--- | :--- | :---: | :---: |
| 1 | `/home/dev` | Personal NAS NFS PVC (`<user>-home`) | `40Gi` (RWO) | Persistent |
| 2 | `/opt/isaac-assets`, `/opt/robot-skills` (+ optional `/opt/isaac-sim`) | Shared NAS NFS ROX PVCs (`isaac-assets-rox`, `robot-skills-rox`) | Shared (ROX, `readOnly: true`) | Persistent (RO) |
| 3 | `/home/dev/.local/share/containers` | Node-local `emptyDir` | `60Gi` | Ephemeral (`overlay` `graphroot`) |
| 4 | `/home/dev/.cache` | Node-local `emptyDir` | `10Gi` | Ephemeral (wiped on Pod restart) |
| 5 | `/tmp` | Node-local `emptyDir` | `8Gi` | Ephemeral |
| 6 | `/dev/shm` | Memory `emptyDir` (`medium: Memory`) | `4Gi` | Ephemeral (RAM) |
| 7 | `/run/user/1000` | Memory `emptyDir` (`medium: Memory`) | `1Gi` | Ephemeral (RAM: `podman.sock`, dynamic XRDP TLS) |
| + | `/etc/containers/registries.conf` | Shared ConfigMap (`robot-registries-conf`) | `subPath`, `readOnly: true` | Air-gap mirror config |

- **cuRobo / Warp JIT Cache Trade-off**: `/home/dev/.cache` (`10Gi`) is ephemeral and wiped on Pod restart (causing cold Warp/CUDA JIT recompile). Store persistent cuRobo/Warp caches on NAS at `/home/dev/.local/curobo_cache/{warp,curobo}` (counts toward 40Gi NAS quota / 85% alert) or set `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR`.

## ROS 2 Jazzy & FastDDS
- `ROS_DISTRO=jazzy`, `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`, `RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}`, `ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}`
- `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`, `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`
- `/etc/ros/fastdds-localhost.xml` enforces strict `127.0.0.1` UDPv4-only **WITHOUT SHM** (`useBuiltinTransports=false`, 16 MB buffers, `65500` `maxMessageSize`).
- Outer-Pod-only opt-in SHM: set `ROS_FASTDDS_PROFILE=shm` to switch outer Pod nodes to `/etc/ros/fastdds-shm.xml` (64MB Zero-Copy SHM + UDPv4); outer↔inner `mig-podman` **MUST** keep `/etc/ros/fastdds-localhost.xml` unless `MIG_PODMAN_SHARE_IPC=1`.
- `CMAKE_BUILD_PARALLEL_LEVEL=4`, `MAKEFLAGS=-j4`

## Isaac Sim 6.2 (Kit 110) & Blender 4.5 + MCP
- **Install root**: `/opt/isaac-sim` (optional ROX PVC; fallback `/mnt/shared/isaac-sim-6.2`).
- **Assets & Skills ROX**: `/opt/isaac-assets` (`ISAACSIM_ASSET_ROOT`, fallbacks `/opt/isaac-sim-assets`, `/mnt/shared/isaac-sim-assets`); `/opt/robot-skills` (`ROBOT_SKILL_DIR`).
- **User root & overrides**: `/home/dev/.isaac-sim-6.2` (`ISAAC_USER_ROOT`); `ISAAC_CACHE_ROOT`, `ISAAC_KIT_PORTABLE_ROOT`, `ISAAC_XDG_ROOT`.
- **Launcher & Remote**: `launch-isaac-sim` (`--portable-root $ISAAC_KIT_PORTABLE_ROOT`); remote Python server `127.0.0.1:${ISAAC_SIM_API_PORT:-8226}`.
- **Blender 4.5 + MCP**: `blender-mcp-launch` starts Blender with `blender_mcp.pth` on `127.0.0.1:${BLENDER_MCP_PORT:-9876}`.

## Rootless Podman (`mig-podman`), Display (HTTP-Only XFCE4 X11) & Monitoring
- **Container runtime**: `mig-podman` (`DOCKER_HOST=unix:///run/user/1000/podman.sock`, `overlay` on 60Gi B3 `emptyDir` with `vfs` fallback, `--user 0:0`, `--shm-size=2g`, GPU passthrough, multi-arch `LIB_DIR` & `XAUTHORITY` auto-detection). Under default `mountTun: false`, use `network_mode: host` in `docker compose`; prune layers with `podman-prune-safe`.
- **Display & Remote Access (Pure Air-Gap / HTTP-Only)**: Selkies XFCE4 X11 (`8080`, `SELKIES_ENABLE_HTTPS=false`, `SELKIES_ENABLE_INTERPOSERS=false`, `XDG_RUNTIME_DIR=/tmp/runtime-dev`, WebSockets `jpeg` fallback & WebRTC `udpMuxPort` `59001–59100` + `rtc-config-airgap.json`), XRDP (`3389` / `rdp-ws` `3390` with dynamic `/run/user/1000/xrdp/key.pem` `0600`), SSH (`${SSH_PORT:-2222}` / `ssh-ws` `2223` with `/home/dev/.ssh/host_keys`), built-in `browser` (Epiphany).
- **Fleet CI & Read-Only Monitoring**: `fleet/{teams.yaml,tenants.csv}` → `scripts/render-fleet.sh` → `scripts/verify-deploy.sh`; host tuning via `scripts/init-gpu-node.sh` (4 GPU nodes only); in-Pod validation via `scripts/smoke-test-tenant.sh`. Observability is read-only (`tenant-gpu-status`, `monitoring/prometheus-alerts.yaml`, `monitoring/grafana-gpu-fleet.json`; no auto-reclaim CronJob).
