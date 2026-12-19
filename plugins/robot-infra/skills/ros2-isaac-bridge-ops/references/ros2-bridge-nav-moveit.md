# ROS 2 Jazzy + Isaac Sim Bridge, Nav2, MoveIt 2

## Environment & FastDDS (`robot-infra` v3.0)

1. Host Pod defaults (`/etc/profile.d/99-robotics-env.sh`, fixed `dev` UID 1000):
   - `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
   - `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`
   - `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml`
   - `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` (strict `127.0.0.1` UDPv4-only,
     no SHM, 16 MB buffers, `<useBuiltinTransports>false</useBuiltinTransports>`; outer-Pod-only opt-in `ROS_FASTDDS_PROFILE=shm` -> `/etc/ros/fastdds-shm.xml`)
   - `DOCKER_HOST=unix:///run/user/1000/podman.sock`
2. Outer <-> inner Rootless Podman (`mig-podman`): run inner ROS 2 / Isaac containers with
   `mig-podman run --network=host` and pass matching `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`,
   `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and `/etc/ros/fastdds-localhost.xml` (UDPv4-only without SHM).
3. Multi-tenant air-gap isolation: each tenant pod has a dedicated `ROS_DOMAIN_ID` and
   zero-interference Kubernetes `NetworkPolicy` (`part-of: robot-infra` + `component: tenant`) blocking cross-pod DDS/network traffic.
4. Never export `LD_LIBRARY_PATH` inside a running Isaac Sim. Fix the parent shell, relaunch.
   Do not mix Isaac's bundled `ros2.core/jazzy/lib` with a different system distro.
5. Enable the bridge: `ISAAC_ENABLE_ROS2_BRIDGE=1` or `--enable isaacsim.ros2.bridge`.
   Extensions: `isaacsim.ros2.core`, `.nodes`, `.bridge`, `.tf_viewer`, `.urdf`, `.examples`,
   `.sim_control`.

## OmniGraph nodes (`isaacsim.ros2.bridge.*`)

| Direction | Nodes |
|---|---|
| Publish | `ROS2PublishClock`, `PublishJointState`, `PublishOdometry`, `PublishLaserScan`, `PublishImage`, `PublishCameraInfo`, `PublishTransformTree`, `PublishPointCloud`, `PublishImu`, `PublishSemanticLabels`, `PublishRgbd`, `PublishBoundingBox2D/3D` |
| Subscribe | `ROS2SubscribeJointState`, `SubscribeTwist`, `SubscribeAckermannDrive` |
| Generic | `ROS2Publisher`, `ROS2Subscriber` |

Pattern: `omni.graph.action.OnPlaybackTick` -> `execIn` of every publisher; time from
`isaacsim.core.nodes.IsaacReadSimulationTime` into `ROS2PublishClock`.

**Play-gated:** graphs run only while the timeline plays. Create graphs while stopped, then play,
so a fleet starts atomically. Camera publishers need a render product attached.

## Namespacing (multi-robot)

One shared `/clock`. Per robot `<name>`: `/<name>/odom`, `/<name>/scan`, `/<name>/joint_states`,
subscribe `/<name>/cmd_vel`; frames `<name>/odom`, `<name>/base_link`, `<name>/lidar_link`; `/tf`
carries each robot subtree. Keep OmniGraph namespace, TF frame prefix, and Nav2 config aligned.
Keep at least 2 m between mobile robots and 1.5x reach between arms.

## Simulation time

- Isaac publishes `/clock`; every consumer needs `use_sim_time: true` (launch argument and
  parameter file). Mixed wall/sim time breaks TF, Nav2, and timers.
- Verify before any timed command: `ros2_live_probe.py clock-check` must report `advancing: true`.
- `rclpy`/`rclcpp` timers follow the node clock when `use_sim_time` is set; do not use wall sleeps
  to assert sim timing.

## Nav2

Needs `/odom`, `/tf` (`odom -> base_link` and `map -> odom` from localization), `/scan` or point
cloud, `/joint_states` when the controller uses it, and `/cmd_vel` subscription. Set
`use_sim_time: true` in `nav2_params.yaml`. Do not enable `Spin`/`BackUp` recovery behaviors on
unvalidated hardware by default.

## MoveIt 2 and `ros2_control`

Preinstalled in the image: `MoveItPy`, `moveit_servo`, `moveit_setup_assistant`,
`moveit_resources_panda_moveit_config`.
- Typical sim path: `ROS2SubscribeJointState` driven by a trajectory/joint controller topic,
  `ROS2PublishJointState` back to `/joint_states`, TF from `ROS2PublishTransformTree`.
- Check joint names, order, and units against the URDF and message definition, not assumptions.
- Time-parameterize and collision-check plans before execution. For `ros2_control`, controller
  state and hardware interface state are separate facts; read both.

## QoS on FastDDS (`rmw_fastrtps_cpp`)

| Publisher | Subscriber | Result |
|---|---|---|
| RELIABLE | RELIABLE | OK |
| RELIABLE | BEST_EFFORT | OK |
| BEST_EFFORT | RELIABLE | **No data** (incompatible) |
| TRANSIENT_LOCAL | TRANSIENT_LOCAL (RELIABLE) | Late joiner gets last sample |
| TRANSIENT_LOCAL | VOLATILE | Connects, no retained sample |
| VOLATILE | TRANSIENT_LOCAL | Incompatible |
| BEST_EFFORT TRANSIENT_LOCAL | any | FastDDS serves no past samples |

Sensor topics are usually `BEST_EFFORT`; subscribe with `qos_profile_sensor_data`. Compatible QoS
does not prove freshness. Use `ros2_live_probe.py qos-check --topic <t>`.

## MCAP Bags

`ros2 bag record` uses MCAP by default on Jazzy. Pass topics with `--topics /a /b` (positional
topics are deprecated). Record `/clock`, `/tf`, `/tf_static`, commands, and sensor topics for
any run you may need to replay with `--clock`.

## MoveIt 2 Jazzy + FollowJointTrajectory + RViz2 Production Pattern
- **Launch Parameters**: Load `kinematics.yaml` and `joint_limits.yaml` via `yaml.safe_load` under `robot_description_kinematics` and `robot_description_planning`. Set `planning_pipelines: ["ompl"]` and `ompl.planning_plugins: ["ompl_interface/OMPLPlanner"]`.
- **Controller Bridge**: Use `MoveItSimpleControllerManager` (`moveit_controllers.yaml`) with `FollowJointTrajectory` (`/arm_controller/follow_joint_trajectory`) bridged to Isaac Sim `/joint_command` & `/joint_states` (`use_sim_time:=true`).
- **RViz2**: Always launch with `-d <pkg>/config/<name>.rviz` (`Fixed Frame: base_link`, `RobotModel`, `TF`, `MotionPlanning`, `MarkerArray`).

### MoveIt 2 Jazzy + External GPU Planner (Rootless Podman Decoupled Pattern)
Because upstream `isaac_ros_cumotion` lacks a native ROS 2 Jazzy MoveIt 2 plugin, run the GPU motion planner in an inner rootless `mig-podman` container (`--network=host`) and bridge it to outer Isaac Sim 6.2 + MoveIt 2 + RViz2:
- **FastDDS**: Both inner container and outer Pod must use `127.0.0.1` UDPv4-only (`fastdds-localhost.xml`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, no SHM).
- **B3 + NAS JIT Cache**: Under v3.0, `/home/dev/.cache` (`10Gi` `emptyDir`) is ephemeral; mount `/home/dev/.local/curobo_cache/{warp,curobo}` (persistent NAS) or set `WARP_CACHE_DIR` / `CUROBO_CACHE_DIR` to avoid cold Warp/cuRobo JIT recompilation across Pod restarts.
- **Interfaces**: Inner planner reads `/joint_states` and `/clock`, validates collisions via MoveIt `/check_state_validity`, and executes trajectories via `/arm_controller/follow_joint_trajectory`.
- **SSOT**: Share `robot_spec.yaml` + `scenario_targets.yaml` across both inner planner and outer MoveIt 2 / Isaac Sim.
