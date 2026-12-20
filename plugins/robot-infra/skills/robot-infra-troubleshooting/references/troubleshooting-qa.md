# Robot-Infra v3.0 Troubleshooting Q&A (Multi-Tenant Air-Gap)

## 1. MIG +gfx & Vulkan
- **Symptom**: `vulkaninfo --summary` shows `llvmpipe` or no NVIDIA device.
- **Fix**: Ensure Pod requested a `+gfx` MIG slice and `NVIDIA_DRIVER_CAPABILITIES=all`. Never bypass with `ISAAC_SKIP_PREFLIGHT=1` for GUI/rendering.

## 2. B3 + NAS Storage, Isaac Sim 6.2 ROX PVC & Kit 110
- **Symptom**: `PermissionError` writing to `/opt/isaac-sim`, `/opt/isaac-assets`, or `/opt/robot-skills`, or `kit/portable.txt` warning.
- **Fix**: Always launch via `launch-isaac-sim` (`--portable-root $ISAAC_KIT_PORTABLE_ROOT`, writable `/home/dev/.isaac-sim-6.2`, offline `ISAACSIM_ASSET_ROOT=/opt/isaac-assets`). Never remove `readOnly: true` from ROX PVCs.
- **Symptom**: `omni.hydra.rtx` fails to create scene renderer in headless mode when `/opt/isaac-sim` is mounted `:ro`.
- **Fix**: Keep `/opt/isaac-sim` `:ro` (preserving multi-tenant `ROX` isolation). Launch via `launch-isaac-sim --python` with `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, explicit `width`, `height`, `renderer="RayTracedLighting"`, and Kit 110 `isaacsim.*` imports.
- **Symptom**: Warp / cuRobo / shader JIT caches recompile after every Pod restart, or `RobotTenantEmptyDirUsageHigh` / `RobotTenantNasPvcUsageHigh` fires.
- **Fix**: Under v3.0 dual-mode storage, `/home/dev/.local/share/containers` (`60Gi`) **defaults to persistent `robot-local-path` local NVMe PVC** (survives Pod restarts on the same GPU node; wiped only if deployed with legacy `--containers-mode emptyDir`), while `/home/dev/.cache` (`10Gi`) and `/tmp` (`8Gi`) are **STILL ephemeral `emptyDir`** (18Gi combined ephemeral budget in default PVC mode vs 78Gi in `emptyDir` mode). Store persistent Warp/cuRobo JIT caches on NAS at `/home/dev/.local/curobo_cache/{warp,curobo}` (via `WARP_CACHE_DIR`/`CUROBO_CACHE_DIR`, watching 40Gi NAS quota), and run `podman-prune-safe` to free `overlay` container layers.
- **Symptom**: `env_preflight.py` reports `containers_dir_on_nfs`, or Podman `overlay` fails on `/home/dev/.local/share/containers`.
- **Fix**: Rootless Podman `overlay` on NFS (`nas-nfs`) is strictly forbidden. Ensure `/home/dev/.local/share/containers` is backed by the `robot-local-path` local NVMe PVC (default; requires `scripts/init-gpu-node.sh` + one-time `infra/local-path-gpu/local-path-gpu-nodes.yaml` with `rancher/local-path-provisioner:v0.0.39` + `busybox:1.38-musl`) or legacy `--containers-mode emptyDir` (does NOT need `local-path-provisioner`/`busybox`).
- **Symptom**: Kit hangs on startup or `/dev/shm` (`4Gi` Memory `emptyDir`) full.
- **Fix**: Run `pgrep -af kit/kit` to confirm no Kit process is running, then remove your own stale `/dev/shm/carb-*` files.

## 3. Selkies XFCE4 X11 (HTTP-Only), Dynamic XRDP TLS & SSH
- **Symptom**: Isaac Sim or Blender segfaults or fails to initialize GL/Vulkan under Selkies, or browser refuses WebSockets/WebRTC without HTTPS / ICE candidate fails in Air-Gap.
- **Fix**: Ensure `SELKIES_ENABLE_INTERPOSERS=false` (no Selkies `LD_PRELOAD`), `SELKIES_ENABLE_HTTPS=false`, `XDG_RUNTIME_DIR=/tmp/runtime-dev`, and XFCE4 X11 session (`DISPLAY` set). For non-HTTPS browsers use `SELKIES_MODE=websockets` (`jpeg` fallback) or `SELKIES_MODE=webrtc` with unique `udpMuxPort` (`59001–59100`) + `config/rtc-config-airgap.json`; `charts/robot-workspace` automatically injects `SELKIES_WEBRTC_PUBLIC_IP` from `status.hostIP` when `udpMuxPort > 0` and `selkies.publicIpOverride` is unset.
- **Symptom**: XRDP TLS handshake fails or `env_preflight.py` warns `static_xrdp_key_present` / `xrdp_key_permissions`.
- **Fix**: v3.0 must NOT ship static `/etc/xrdp/{key,cert}.pem`. Verify dynamic `/run/user/1000/xrdp/key.pem` (`chmod 600`) and `cert.pem` exist and `rdp-ws` listens on `3390`.
- **Symptom**: SSH host key changes on Pod restart, wrong port, or `RMW_IMPLEMENTATION` missing over SSH.
- **Fix**: Verify OpenSSH binds `${SSH_PORT:-2222}` (`ssh-ws` `2223`), persists host keys in `/home/dev/.ssh/host_keys` on the tenant NAS PVC, and uses v3.0 `start-sshd.sh` (which preserves `RMW_IMPLEMENTATION` and FastDDS profile variables).

## 4. ROS 2 Jazzy FastDDS (`SUBNET` + `fastdds-localhost.xml` / `fastdds-shm.xml`)
- **Symptom**: Nodes fail to discover each other, or FastDDS fails with SHM/multicast errors across outer Pod ↔ inner `mig-podman`.
- **Fix**: Confirm `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and both `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` point to `/etc/ros/fastdds-localhost.xml` (127.0.0.1 UDPv4-only without SHM). `ROS_FASTDDS_PROFILE=shm` (`/etc/ros/fastdds-shm.xml`) is outer-Pod-only unless `MIG_PODMAN_SHARE_IPC=1`. Never use legacy `LOCALHOST` or `/etc/ros/fastdds.xml`.

## 5. Rootless Podman (`mig-podman`) & Air-Gap Registry
- **Symptom**: `Cannot connect to the Docker daemon`, image pull fails in Air-Gap, or `apt-get` / `podman build` fails.
- **Fix**: Check `DOCKER_HOST=unix:///run/user/1000/podman.sock`, `/etc/containers/storage.conf` (`overlay` on `/home/dev/.local/share/containers/storage` backed by `robot-local-path` local NVMe PVC [default] or legacy B3 `emptyDir`, `runroot=/run/user/1000/containers`), and `/etc/containers/registries.conf` (`robot-registries-conf`). Pass `-o APT::Sandbox::User="root"` to `apt-get` in single-UID mode. Under `mountTun: false`, use `--network=host` / `network_mode: host` in `docker compose`.
- **Symptom**: `podman` exits `125` with `database configuration mismatch` after upgrading a legacy v2.x Podman volume to v3.0.
- **Fix**: v3.0 `start-podman-service.sh` auto-migrates empty legacy `db.sql` `DBConfig` paths (saving `.pre-v3-migrate.bak`); if legacy containers still exist, clean the retained `/var/lib/robot-local-path` PV directory (PVC mode) or recreate the Pod (legacy `emptyDir` mode).

## 6. Air-Gap Security, Dual Charts & Read-Only Monitoring
- **Symptom**: `env_preflight.py` warns `k8s_sa_token_present`, `verify-deploy.sh` fails, or GPU/VRAM metrics are missing in Grafana/Prometheus.
- **Fix**: Render manifests via `fleet/{teams.yaml,tenants.csv}` + `scripts/render-fleet.sh` (`charts/robot-platform` + `charts/robot-workspace`; see `robot-infra/doc/from-zero-deployment-guide.md`) and pass `scripts/verify-deploy.sh` (0 RBAC, 0 Cluster-Scoped, 0 DaemonSet, `automountServiceAccountToken: false`, non-empty `NetworkPolicy` `podSelector`, strict NFS rejection for `containers`). Verify runtime inside Pod with `scripts/smoke-test-tenant.sh` and GPU usage via `tenant-gpu-status` or read-only Prometheus/Grafana (`monitoring/prometheus-alerts.yaml`, `grafana-gpu-fleet.json` using `DCGM_FI_DEV_GPU_UTIL`, `DCGM_FI_DEV_FB_USED`, `DCGM_FI_DEV_FB_FREE`). Never use `s3://` or `omniverse://`; use `/opt/isaac-assets`.

## 7. Blender 4.5 + MCP (`127.0.0.1:9876`)
- **Symptom**: Port `9876` closed or `validate_isaac_ros.py --blender-script` warns `blender-no-collision-proxy`.
- **Fix**: Launch via `blender-mcp-launch`. Add `COL_Collision` / collision proxy meshes, call `transform_apply`, set `scale_length = 1.0`, and keep `export_materials=True`.
