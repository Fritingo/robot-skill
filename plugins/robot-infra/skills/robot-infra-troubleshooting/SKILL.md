---
name: robot-infra-troubleshooting
description: >-
  Diagnose and fix failures in Fritingo/robot-infra v6 Pods: MIG +gfx / Vulkan errors,
  read-only PVC & --portable-root issues, Isaac Sim 6.2 Kit 110 hangs/crashes, ROS 2 Jazzy
  FastDDS/CycloneDDS/Zenoh & /clock/QoS mismatches, ros-bridge disconnects, and Blender-MCP
  (port 9876) or USD export issues. (除錯、MIG/Vulkan、Kit 卡死、DDS/QoS、Blender-MCP 異常)
---

# Robot-Infra Troubleshooting

Use this skill when preflight, Isaac Sim 6.2, ROS 2 Jazzy, `ros-bridge`, or Blender-MCP fails.

## 1. Triage Order

1. Run [env_preflight.py](../robot-infra-orchestrator/scripts/env_preflight.py) to capture GPU/Vulkan, PVC, `/dev/shm`, DDS, and port (`8226`, `9876`) state.
2. Match the symptom in [references/troubleshooting-qa.md](references/troubleshooting-qa.md).
3. After fixing, re-run [validate_isaac_ros.py](../robot-infra-orchestrator/scripts/validate_isaac_ros.py) or `env_preflight.py` to confirm.

## 2. Quick Fixes by Subsystem

| Subsystem | Symptom | Immediate Action |
| :--- | :--- | :--- |
| **MIG / Vulkan** | `vulkaninfo` lacks NVIDIA | Request a `+gfx` MIG profile with `NVIDIA_DRIVER_CAPABILITIES=all`. |
| **RO PVC** | `PermissionError` in `/opt/isaac-sim` | Use `launch-isaac-sim` or pass `--portable-root $ISAAC_KIT_PORTABLE_ROOT`. |
| **Kit 110 Hang** | Stale `/dev/shm/carb-*` or freeze | Stop Kit (`pgrep -af kit/kit`), clean your own `/dev/shm/carb-*`. |
| **ROS 2 DDS** | No discovery / multicast error | Keep `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + `/etc/ros/fastdds.xml`. |
| **`ros-bridge`** | Cross-Pod topics missing | Check `ros-bridge status` and `ALLOW` list; verify Zenoh WebSocket URL. |
| **Blender-MCP** | Port `9876` closed | Start with `blender-mcp-launch`; verify `mcp-for-blender` is enabled. |
