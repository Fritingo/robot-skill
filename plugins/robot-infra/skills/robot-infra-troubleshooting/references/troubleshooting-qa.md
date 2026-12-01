# Robot-Infra v6 Troubleshooting Q&A

## GPU, MIG & Vulkan
- **`vulkaninfo --summary` has no NVIDIA device**: The Pod lacks a `+gfx` MIG slice or `NVIDIA_DRIVER_CAPABILITIES=all`. Do not bypass with `ISAAC_SKIP_PREFLIGHT=1` for rendering workloads.
- **Swapchain / black frame**: Ensure `SimulationApp({"headless": ..., "width": 1280, "height": 720})` sets explicit `width` and `height`, and the scene has lighting (`DomeLight` + `DistantLight`).

## Isaac Sim 6.2 (Kit 110) & Read-Only PVCs
- **`kit/portable.txt` / RO PVC write failure**: `/opt/isaac-sim` (or `/mnt/shared/isaac-sim-6.2`) is read-only. Always use `launch-isaac-sim` or pass `--portable-root $ISAAC_KIT_PORTABLE_ROOT`.
- **`ModuleNotFoundError: omni.isaac.*`**: Kit 110 uses `isaacsim.*` namespaces. Update imports and OmniGraph node types (`isaacsim.ros2.bridge.*`).
- **`/dev/shm` full or stale `carb-*` files**: Check `df -h /dev/shm`. If no `kit/kit` process is running, remove your own stale `/dev/shm/carb-*` files.

## ROS 2 Jazzy & DDS
- **FastDDS (v6 default)**: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds.xml`.
- **CycloneDDS**: `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml`.
- **Zenoh**: `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, check `zenoh-bridge-ros2dds` and `ZENOH_ROUTER_CHECK_ATTEMPTS=5`.
- **Cross-Pod**: Use `ros-bridge` (Zenoh WebSocket) instead of DDS multicast.

## Blender 4.5 & MCP
- **Port `127.0.0.1:9876` not listening**: Run `blender-mcp-launch` and confirm `mcp-for-blender` is installed.
- **Wrong scale or missing materials in Isaac Sim**: Set `scene.unit_settings.scale_length = 1.0` (meters), call `bpy.ops.object.transform_apply(...)`, and keep `export_materials=True` in `bpy.ops.wm.usd_export(...)`.
