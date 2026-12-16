# Robot-Infra Troubleshooting Q&A (`minimal` Multi-Tenant Air-Gap)

## 1. MIG +gfx & Vulkan
- **Symptom**: `vulkaninfo --summary` shows `llvmpipe` or no NVIDIA device.
- **Fix**: Ensure Pod requested a `+gfx` MIG slice and `NVIDIA_DRIVER_CAPABILITIES=all`. Never bypass with `ISAAC_SKIP_PREFLIGHT=1` for GUI/rendering.

## 2. Isaac Sim 6.2 Read-Only PVC & Kit 110
- **Symptom**: `PermissionError` writing to `/opt/isaac-sim/kit/...` or `kit/portable.txt` warning.
- **Fix**: Always launch via `launch-isaac-sim` (passes `--portable-root $ISAAC_KIT_PORTABLE_ROOT` and writable `~/.isaac-sim-6.2`).
- **Symptom**: `omni.hydra.rtx` fails to create scene renderer in headless mode when `/opt/isaac-sim` is mounted `:ro`.
- **Fix**: **NEVER** remove `:ro` from `/opt/isaac-sim` (removing `:ro` breaks multi-tenant `ROX` PVC isolation). Instead, launch via `launch-isaac-sim --python` with `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, explicit `width`, `height`, and `renderer="RayTracedLighting"`, and Kit 110 `isaacsim.*` imports.
- **Symptom**: Kit hangs on startup or `/dev/shm` full.
- **Fix**: Run `pgrep -af kit/kit` to confirm no Kit process is running, then remove your own stale `/dev/shm/carb-*` files.

## 3. Selkies `LD_PRELOAD` Interposers
- **Symptom**: Isaac Sim or Blender segfaults or fails to initialize GL/Vulkan under Selkies.
- **Fix**: Ensure `SELKIES_ENABLE_INTERPOSERS=false` and `LD_PRELOAD` does not contain Selkies interposer libraries.

## 4. ROS 2 Jazzy FastDDS (`SUBNET` + `fastdds-localhost.xml`)
- **Symptom**: Nodes fail to discover each other, or FastDDS fails with SHM/multicast errors.
- **Fix**: Confirm `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and both `FASTRTPS_DEFAULT_PROFILES_FILE` and `FASTDDS_DEFAULT_PROFILES_FILE` point to `/etc/ros/fastdds-localhost.xml` (127.0.0.1 UDPv4-only without SHM). Do not use legacy `LOCALHOST` or `/etc/ros/fastdds.xml`.

## 5. Rootless Docker / Podman (`mig-podman`)
- **Symptom**: `Cannot connect to the Docker daemon` or container `/dev/shm` OOM.
- **Fix**: Check `DOCKER_HOST=unix:///run/user/$(id -u)/podman.sock`. Use `mig-podman` which configures `--user 0:0`, `--shm-size=2g`, and `overlay` with `vfs` fallback.
- **Symptom**: `apt-get` fails inside single-UID rootless container build, or `podman build` fails without `/dev/net/tun`, or slow JIT / storage bloat.
- **Fix**: Pass `-o APT::Sandbox::User="root"` to `apt-get` in single-UID mode. Use `mig-podman build --network=host` (auto-injected when `/dev/net/tun` is absent). Mount persistent JIT caches (e.g., CUDA/Warp/Torch) across runs, and prefer an `overlay` PVC over `vfs` storage to avoid slow copy-up and disk bloat.

## 6. Air-Gap & Multi-Tenant Security
- **Symptom**: `env_preflight.py` warns `k8s_sa_token_present`, or asset download fails.
- **Fix**: Set `automountServiceAccountToken: false` in the Pod/Chart. Never use `s3://` or `omniverse://` URLs; use `/opt/isaac-sim-assets` (`ISAACSIM_ASSET_ROOT`).

## 7. Blender 4.5 + MCP (`127.0.0.1:9876`)
- **Symptom**: Port `9876` closed or `validate_isaac_ros.py --blender-script` warns `blender-no-collision-proxy`.
- **Fix**: Launch via `blender-mcp-launch`. Add `COL_Collision` / collision proxy meshes, call `transform_apply`, set `scale_length = 1.0`, and keep `export_materials=True`.
