# Robot-Infra v3.0 Multi-Tenant Air-Gap Environment Reference

Ground truth from `Fritingo/robot-infra` **v3.0.0** (`SPEC.md`, `doc/from-zero-deployment-guide.md`, `infra/local-path-gpu/local-path-gpu-nodes.yaml`, `config/99-robotics-env.sh`, `config/fastdds-localhost.xml`, `config/fastdds-shm.xml`, `config/storage.conf`, `scripts/launch-isaac-sim`, `scripts/mig-podman`, `scripts/render-fleet.sh`, `scripts/verify-deploy.sh`, `scripts/init-gpu-node.sh`, `scripts/smoke-test-tenant.sh`, `charts/robot-platform/`, `charts/robot-workspace/`, `fleet/{teams.yaml,tenants.csv}`).

## Ecosystem Version Matrix
- `Fritingo/robot-infra`: **v3.0.0** (`fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`; internal mirror `registry.internal:5000/robot-infra/workspace:3.0.0`; dual zero-loop Helm charts `robot-platform` & `robot-workspace` `3.0.0`)
- `Fritingo/robot-skill`: **v3.3.0** (`fritingo/robot-skill:v3`, `:v3.3.0`, `:latest`)
- `Fritingo/robot-curobo`: **v1.2.0** (`fritingo/robot-curobo:v1`, `:v1.2.0`, `:latest`)

## Complete Air-Gap Docker Images Inventory
See `robot-infra/doc/from-zero-deployment-guide.md` for full build/mirror commands (`docker save`/`load`/`push`):
1. **Production Air-Gap Runtime Images**:
   - **A1. Core Workspace (ALWAYS required)**: `registry.internal:5000/robot-infra/workspace:3.0.0` (built from `robot-infra/Dockerfile`; Docker Hub public tags: `fritingo/robot-infra:v3.0.0`, `:minimal`, `:latest`).
   - **A2. `robot-local-path` PVC Mode ONLY** (deployed once via `infra/local-path-gpu/local-path-gpu-nodes.yaml`; **NOT needed** in `--containers-mode emptyDir`):
     - `registry.internal:5000/rancher/local-path-provisioner:v0.0.39` (mirrored from `docker.io/rancher/local-path-provisioner:v0.0.39` / `fritingo/robot-infra:local-path-provisioner-v0.0.39`) — GPU-isolated local NVMe PVC controller (`PROVISIONER_NAME: robot-infra.io/local-path`).
     - `registry.internal:5000/library/busybox:1.38-musl` (mirrored from `docker.io/library/busybox:1.38-musl` / `fritingo/robot-infra:busybox-1.38-musl`) — transient helper Pod running `setup` (`mkdir -m 0755` + `chown 1000:1000`) and `teardown` under `/var/lib/robot-local-path`.
   - **A3. Optional Tenant / Smoke-Test Inner Container Images** (pulled inside Pod via `mig-podman` / `docker compose` through `/etc/containers/registries.conf`):
     - `registry.internal:5000/robot-curobo:v2-jazzy` (in-Pod default tag: `localhost/robot-curobo:v2-jazzy`; built from `robot-curobo/docker/Dockerfile.curobo` — NOT `fritingo/robot-curobo:v1.2.0`)
     - `registry.internal:5000/library/ubuntu:24.04` (`ubuntu:24.04` — `smoke-test-tenant.sh` Gate A.3 `SMOKE_GPU_IMAGE`)
     - `registry.internal:5000/library/busybox:1.38-musl` (`busybox:1.38-musl` — `smoke-test-tenant.sh` Gate C.3 `SMOKE_COMPOSE_IMAGE`, unified with A2 helper replacing `alpine:3.20`)
     - `registry.internal:5000/library/ros:jazzy-ros-base` (or `osrf/ros:jazzy-ros-base` — `SMOKE_ROS_IMAGE` / `Dockerfile.curobo` `BASE_IMAGE`)
2. **B. Offline Skill Distribution Bundles** (NOT K8s runtime Pods; built on `busybox:1.38-musl`, extracted once onto `/opt/robot-skills` ROX PVC):
   - `fritingo/robot-skill:v3.3.0` (`:v3`, `:latest`)
   - `fritingo/robot-curobo:v1.2.0` (`:v1`, `:latest`) — skill bundle zip only, NOT a cuRobo runtime image
3. **C. External Build-Machine Base Images** (build-time `FROM` ONLY — NOT pulled by K8s cluster):
   - `node:22-slim`, `golang:1.26.12-bookworm`, `ubuntu:24.04` (`robot-infra/Dockerfile`)
   - `ros:jazzy-ros-base` (`robot-curobo/docker/Dockerfile.curobo`)
   - `busybox:1.38-musl` (`robot-skill/Dockerfile.bundle`, `robot-curobo/Dockerfile.bundle`, `robot-infra/scripts/split-push-b64.sh`)
4. **D. Cluster Pre-Existing Infra** (NOT deployed by `robot-infra`): `ingress-nginx`, CoreDNS/`kube-dns`, NVIDIA GPU Operator / `nvidia-device-plugin` / `dcgm-exporter`, Prometheus & Grafana, NAS NFS CSI (`nas-nfs`).

## Topology, Security & Zero-RBAC Isolation
- **Scale & Placement**: 100 concurrent tenants across 4 dedicated GPU nodes (`workload=robot-gpu`, ~25–30 tenants/node with `topologySpreadConstraints`) in 5 team Namespaces (`robot-team-a`..`robot-team-e`, 20 tenants/team; team `ResourceQuota`: `45` PVCs / `2600Gi` storage in default PVC mode).
- **Single-Container, Zero Sidecars, Zero RBAC in `charts/` & `deploy/`**: Pure Namespace-scoped resources only; **0** `DaemonSet`, `Role`, `RoleBinding`, `ClusterRole`, `ClusterRoleBinding`, `ServiceAccount`, `CRD`, or Global/Cluster NetworkPolicies in rendered manifests. Every tenant Pod sets `automountServiceAccountToken: false`. The optional one-time cluster-admin manifest `infra/local-path-gpu/local-path-gpu-nodes.yaml` lives outside `charts/`/`deploy/`, uses isolated namespace `robot-local-path`, dedicated RBAC (`robot-local-path-provisioner-role`/`-bind`), dedicated `PROVISIONER_NAME: robot-infra.io/local-path`, non-default `StorageClass` (`is-default-class: "false"`), and `workload=robot-gpu` topology.
- **Zero-Interference `NetworkPolicy`**: Hard-locks `spec.podSelector` to `app.kubernetes.io/part-of: robot-infra` + `app.kubernetes.io/component: tenant` (empty `podSelector: {}` is strictly forbidden).
- **Fixed Container Account**: `dev` (UID/GID `1000`, `/home/dev`, `fsGroup: 1000`, `fsGroupChangePolicy: OnRootMismatch`), `privileged: false`, `capabilities.drop: [ALL]` + 6 minimal caps (`SETUID`, `SETGID`, `CHOWN`, `DAC_OVERRIDE`, `FOWNER`, `AUDIT_WRITE`), `podman-rootless-seccomp.json`, optional AppArmor `Localhost/podman-rootless`.

## B3 + NAS 7-Mount Storage Layout (Dual-Mode Podman Containers)
| # | Mount Path | Backing Volume | Size / Mode | Persistence |
| :---: | :--- | :--- | :---: | :---: |
| 1 | `/home/dev` | Personal NAS NFS PVC (`<user>-home`) | `40Gi` (RWO) | Persistent |
| 2 | `/opt/isaac-assets`, `/opt/robot-skills` (+ optional `/opt/isaac-sim`) | Shared NAS NFS ROX PVCs (`isaac-assets-rox`, `robot-skills-rox`) | Shared (ROX, `readOnly: true`) | Persistent (RO) |
| 3 | `/home/dev/.local/share/containers` | **Default**: Node-local NVMe PVC (`robot-local-path`, `/var/lib/robot-local-path`, `ext4`/`xfs`, `WaitForFirstConsumer`, `Retain`, `helm.sh/resource-policy: keep`)<br>**Optional Legacy**: B3 `emptyDir` (`--containers-mode emptyDir`)<br>**Forbidden**: `nas-nfs` / any NFS StorageClass | `60Gi` (`overlay` `graphroot`) | **Persistent on same GPU node** (PVC default) / Ephemeral (legacy `emptyDir`) |
| 4 | `/home/dev/.cache` | Node-local `emptyDir` | `10Gi` | Ephemeral (wiped on Pod restart) |
| 5 | `/tmp` | Node-local `emptyDir` | `8Gi` | Ephemeral |
| 6 | `/dev/shm` | Memory `emptyDir` (`medium: Memory`) | `4Gi` | Ephemeral (RAM) |
| 7 | `/run/user/1000` | Memory `emptyDir` (`medium: Memory`) | `1Gi` | Ephemeral (RAM: `podman.sock`, dynamic XRDP TLS) |
| + | `/etc/containers/registries.conf` | Shared ConfigMap (`robot-registries-conf`) | `subPath`, `readOnly: true` | Air-gap mirror config |

- **cuRobo / Warp JIT Cache Trade-off**: Even in default `robot-local-path` PVC mode, `/home/dev/.cache` (`10Gi`) is STILL ephemeral `emptyDir` and wiped on Pod restart (causing cold Warp/CUDA JIT recompile). Store persistent cuRobo/Warp caches on NAS at `/home/dev/.local/curobo_cache/{warp,curobo}` (counts toward 40Gi NAS quota / 85% alert) or set `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR`.
- **Node Disk Prerequisites**: `scripts/init-gpu-node.sh` initializes `/var/lib/robot-local-path` (validates local `ext4`/`xfs`, hard-aborts on NFS, recommends `>= 2TB` dedicated NVMe per GPU node for 25 × 60Gi = 1.5TB). `env_preflight.py` inspects `/proc/self/mountinfo` to report `containers_dir.backing_mode` (`local-pvc`, `emptyDir`, or error `containers_dir_on_nfs`).

## ROS 2 Jazzy & FastDDS
- `ROS_DISTRO=jazzy`, `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`, `RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}`, `ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}` (`start-sshd.sh` preserves `RMW_IMPLEMENTATION` in SSH sessions)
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
- **Container runtime**: `mig-podman` (`DOCKER_HOST=unix:///run/user/1000/podman.sock`, `overlay` on 60Gi `robot-local-path` local NVMe PVC [default] or legacy B3 `emptyDir` with `vfs` fallback — never NFS, `--user 0:0`, `--shm-size=2g`, GPU passthrough, multi-arch `LIB_DIR` & `XAUTHORITY` auto-detection). Under default `mountTun: false`, use `network_mode: host` in `docker compose`; prune layers with `podman-prune-safe`.
- **Display & Remote Access (Pure Air-Gap / HTTP-Only)**: Selkies XFCE4 X11 (`8080`, `SELKIES_ENABLE_HTTPS=false`, `SELKIES_ENABLE_INTERPOSERS=false`, `XDG_RUNTIME_DIR=/tmp/runtime-dev`, WebSockets `jpeg` fallback & WebRTC `udpMuxPort` `59001–59100` + `rtc-config-airgap.json`, auto-injecting `SELKIES_WEBRTC_PUBLIC_IP` from `status.hostIP` when `udpMuxPort > 0` and `publicIpOverride` is unset), XRDP (`3389` / `rdp-ws` `3390` with dynamic `/run/user/1000/xrdp/key.pem` `0600`), SSH (`${SSH_PORT:-2222}` / `ssh-ws` `2223` with `/home/dev/.ssh/host_keys`), built-in `browser` (Epiphany).
- **Fleet CI & Read-Only Monitoring**: `fleet/{teams.yaml,tenants.csv}` → `scripts/render-fleet.sh` (default `--containers-mode pvc`, optional `--containers-mode emptyDir`) → `scripts/verify-deploy.sh` (enforces 0 RBAC, 0 Cluster-Scoped, 0 DaemonSet, and strict NFS rejection for `containers`); host tuning via `scripts/init-gpu-node.sh` (4 GPU nodes only); in-Pod validation via `scripts/smoke-test-tenant.sh`. Observability is read-only (`tenant-gpu-status`, `monitoring/prometheus-alerts.yaml` with `18Gi` ephemeral budget in PVC mode vs `78Gi` in `emptyDir` mode, `monitoring/grafana-gpu-fleet.json` using `DCGM_FI_DEV_GPU_UTIL`, `DCGM_FI_DEV_FB_USED`, `DCGM_FI_DEV_FB_FREE`; no auto-reclaim CronJob).
