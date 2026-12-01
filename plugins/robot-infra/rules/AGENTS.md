# Robot-Infra v6 Pod Rules

Non-negotiable invariants for Fritingo/robot-infra v6 Dual-Flavor Pods (ROS 2 Jazzy + Isaac Sim 6.2 / Kit 110 + Blender 4.5).

## 1. ROS 2 Jazzy & DDS Defaults
- **Default RMW**: `rmw_fastrtps_cpp` with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds.xml` (and `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds.xml`), `ROS_DOMAIN_ID=0` (override per user when needed).
- **Alternatives**: `rmw_cyclonedds_cpp` (`CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml`) and `rmw_zenoh_cpp` (`ZENOH_ROUTER_CHECK_ATTEMPTS=5`, `ZENOH_CONFIG_OVERRIDE` SHM enabled).
- **Cross-Pod**: Use `ros-bridge` (Zenoh WebSocket) for cross-Pod or real-robot traffic; never enable multicast on Pod NICs.

## 2. Isaac Sim 6.2 (Kit 110) & Read-Only PVCs
- **Launchers**: Always use `launch-isaac-sim` (sets `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, writable user root `~/.isaac-sim-6.2`, and offline `ISAACSIM_ASSET_ROOT`).
- **Read-Only PVCs**: `/opt/isaac-sim` (fallback `/mnt/shared/isaac-sim-6.2`) and `/opt/isaac-sim-assets` (fallback `/mnt/shared/isaac-sim-assets`) are **read-only**. Never write into them; never hardcode `s3://` or `omniverse://` URLs.
- **Kit 110 Namespaces**: Use `isaacsim.*` (e.g., `isaacsim.SimulationApp`, `isaacsim.core.api`, `isaacsim.ros2.bridge.*`). Never use deprecated `omni.isaac.*`.
- **SimulationApp**: Call `SimulationApp({"headless": ..., "width": ..., "height": ...})` **before** importing any `isaacsim.*` or `omni.*` modules. Always pass explicit `width` and `height`.

## 3. Containers & Display
- **Containers**: Use `mig-podman` (rootless Podman with `BUILDAH_ISOLATION=chroot`, CDI GPU injection).
- **Display**: Dual-stack Selkies (`WAYLAND_DISPLAY` + `DISPLAY` + `XAUTHORITY`); build parallelism capped at `CMAKE_BUILD_PARALLEL_LEVEL=4`.

## 4. Blender 4.5 + MCP + USD
- **Blender MCP**: Launch via `blender-mcp-launch` (`127.0.0.1:9876`, `mcp-for-blender`).
- **USD Export**: Meters (`scale_length = 1.0`), apply transforms before `bpy.ops.wm.usd_export`, and keep `export_materials=True` for Isaac Sim compatibility.

## 5. Safety & Verification (L0–L6)
- **Motion Safety**: Never publish unbounded `/cmd_vel` or joint commands; verify `ros-bridge` mode/ALLOW list before commanding real or bridged hardware.
- **Verification**: Claim only what you ran: L0–L1 (static `validate_isaac_ros.py`), L2 (dry-run/headless boot), L3 (live ROS/Isaac topic check), L4 (rendered frame/sensor check), L5–L6 (closed-loop autonomy/hardware).
