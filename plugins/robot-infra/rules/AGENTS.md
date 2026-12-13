# Robot-Infra Multi-Tenant Air-Gap Pod Rules

Non-negotiable invariants for Fritingo/robot-infra multi-tenant air-gap `minimal` Pods (`docker.io/fritingo/robot-infra:minimal`, ROS 2 Jazzy + MoveIt 2 + Isaac Sim 6.2 / Kit 110 + Blender 4.5).

## 1. Single-Image & Multi-Tenant Air-Gap Isolation
- **Single-Image, Zero Sidecars**: All workloads run inside `fritingo/robot-infra:minimal` with namespace-scoped resources only (`Deployment`, `Service`, `Ingress`, `PVC`, `Secret`, `LimitRange`, `ResourceQuota`, `NetworkPolicy`).
- **Least-Privilege Pod Security**: `automountServiceAccountToken: false` (no `/var/run/secrets/kubernetes.io/serviceaccount/token`), `NetworkPolicy` default-deny Ingress/Egress, `runAsUser: 1000`, `privileged: false`.
- **Selkies Display**: `SELKIES_ENABLE_INTERPOSERS=false` (never inject Selkies `LD_PRELOAD` interposers into Isaac Sim or Blender). Build parallelism capped at `CMAKE_BUILD_PARALLEL_LEVEL=4`.

## 2. ROS 2 Jazzy & FastDDS Defaults
- **Default RMW**: `rmw_fastrtps_cpp` with `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`, `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`, `ROS_DOMAIN_ID=0`.
- **Strict Localhost UDPv4-Only**: `/etc/ros/fastdds-localhost.xml` enforces `127.0.0.1` UDPv4-only **WITHOUT SHM** (`useBuiltinTransports=false`). Never use legacy `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` or `/etc/ros/fastdds.xml`, and never enable multicast on Pod NICs.
- **ROS 2 Engineering Contract (L0–L6)**: Never claim what was not run. Progress strictly through L0–L1 (static `validate_isaac_ros.py` / `colcon` / `package.xml` deps), L2 (headless dry-run), L3 (live ROS 2 topic/node check), L4 (sensor/render check), L5–L6 (closed-loop autonomy/hardware).

## 3. Isaac Sim 6.2 (Kit 110) & Read-Only PVCs
- **Launchers**: Always use `launch-isaac-sim` (sets `--portable-root $ISAAC_KIT_PORTABLE_ROOT`, writable `~/.isaac-sim-6.2`, and offline `ISAACSIM_ASSET_ROOT`).
- **Read-Only PVCs**: `/opt/isaac-sim` and `/opt/isaac-sim-assets` are **read-only**. Never write into them; never hardcode `s3://` or `omniverse://` URLs.
- **Kit 110 Namespaces**: Use `isaacsim.*` (`isaacsim.SimulationApp`, `isaacsim.core.api`, `isaacsim.ros2.bridge.*`). Never use deprecated `omni.isaac.*`.
- **SimulationApp**: Call `SimulationApp({"headless": ..., "width": ..., "height": ...})` **before** importing any `isaacsim.*` or `omni.*` modules. Always pass explicit `width` and `height`.

## 4. Rootless Docker / Podman (`mig-podman`)
- **Containers**: Use `mig-podman` (rootless Podman with `DOCKER_HOST=unix:///run/user/$(id -u)/podman.sock`, `--user 0:0`, `--shm-size=2g`, `overlay` with `vfs` fallback, CDI GPU injection).

## 5. Blender 4.5 + MCP + USD QA Gate
- **Blender MCP**: Launch via `blender-mcp-launch` (`127.0.0.1:9876`, `mcp-for-blender`).
- **USD Export & Collision**: Meters (`scale_length = 1.0`), apply transforms before `bpy.ops.wm.usd_export`, keep `export_materials=True`, and include `COL_Collision` / collision proxy meshes + QA gate before Isaac Sim import.
