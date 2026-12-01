# Robot-Infra v6 Dual-Flavor Environment Reference

Ground truth from `/home/dio/Documents/robot-infra` (`config/99-robotics-env.sh`, `scripts/`).

## ROS 2 Jazzy & DDS
- `ROS_DISTRO=jazzy`
- `ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}`
- `RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}`
- `ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}`
- `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds.xml` (and `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds.xml`)
- `CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml`
- `ZENOH_ROUTER_CHECK_ATTEMPTS=5`
- `ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=true;transport/shared_memory/transport_optimization/pool_size=268435456`
- `CMAKE_BUILD_PARALLEL_LEVEL=4`, `MAKEFLAGS=-j4`

## Isaac Sim 6.2 (Kit 110)
- **Install root**: `/opt/isaac-sim` (fallback `/mnt/shared/isaac-sim-6.2`) — read-only PVC.
- **Assets root**: `/opt/isaac-sim-assets` (fallback `/mnt/shared/isaac-sim-assets`) — read-only PVC (`ISAACSIM_ASSET_ROOT`).
- **User root**: `~/.isaac-sim-6.2` (`ISAAC_USER_ROOT`), writable.
- **Launcher**: `launch-isaac-sim` handles `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, `/dev/shm` checks, and headless/GUI flags.
- **Remote Python server**: `127.0.0.1:8226` (`isaacsim.code_editor.python_server`).

## Blender 4.5 + MCP
- **Launcher**: `blender-mcp-launch` starts Blender 4.5 with `mcp-for-blender` listening on `127.0.0.1:9876`.

## Containers & Display
- **Container runtime**: `mig-podman` (rootless Podman, `BUILDAH_ISOLATION=chroot`, CDI GPU passthrough).
- **Display**: Selkies dual-stack (`WAYLAND_DISPLAY`, `DISPLAY`, `XAUTHORITY` auto-detected in `99-robotics-env.sh`).
