# ROS 2 Jazzy + Isaac Sim bridge, Nav2, MoveIt 2

## Environment decision rule

1. Default: launch through `launch-isaac-sim` (or `isaac-sim.sh` / `python.sh`); the launcher's
   `setup_ros_env.sh` provides the bundled lightweight ROS libs and sets `ROS_DISTRO`,
   `RMW_IMPLEMENTATION`.
2. Need custom message packages or another RMW: source `/opt/ros/jazzy/setup.bash` and your overlay
   in the parent shell before launch. The wrapper already sources Jazzy when no ROS env is loaded.
3. `--no-ros-env` skips auto-sourcing; then the parent shell must supply a complete ROS env.
4. Never export `LD_LIBRARY_PATH` inside a running Isaac Sim. Fix the parent shell, relaunch.
5. Do not mix Isaac's bundled `ros2.core/jazzy/lib` with a different system distro.

Enable the bridge: `ISAAC_ENABLE_ROS2_BRIDGE=1 launch-isaac-sim ...` or `--enable isaacsim.ros2.bridge`.
Extensions: `isaacsim.ros2.core`, `.nodes`, `.bridge`, `.tf_viewer`, `.urdf`, `.examples`, `.sim_control`.

## OmniGraph nodes (`isaacsim.ros2.bridge.*`)

| Direction | Nodes |
|---|---|
| Publish | `ROS2PublishClock`, `PublishJointState`, `PublishOdometry`, `PublishLaserScan`, `PublishImage`, `PublishCameraInfo`, `PublishTransformTree`, `PublishPointCloud`, `PublishImu`, `PublishSemanticLabels`, `PublishRgbd`, `PublishBoundingBox2D/3D` |
| Subscribe | `ROS2SubscribeJointState`, `SubscribeTwist`, `SubscribeAckermannDrive` |
| Generic | `ROS2Publisher`, `ROS2Subscriber` |

Pattern: `omni.graph.action.OnPlaybackTick` -> `execIn` of every publisher; time from
`isaacsim.core.nodes.IsaacReadSimulationTime` into `ROS2PublishClock`. Reference sample:
`source/standalone_examples/api/isaacsim.ros2.bridge/clock.py`.

**Play-gated:** graphs run only while the timeline plays. No topics while stopped or paused. Create
graphs while stopped, then play, so a fleet starts atomically. Camera publishers need a render product
attached. TF can become inconsistent if prim paths change at runtime.

## Namespacing (multi-robot)

One shared `/clock`. Per robot `<name>`: `/<name>/odom`, `/<name>/scan`, `/<name>/joint_states`,
subscribe `/<name>/cmd_vel`; frames `<name>/odom`, `<name>/base_link`, `<name>/lidar_link`; `/tf`
carries each robot subtree. Keep OmniGraph namespace, TF frame prefix and Nav2 config aligned; drift
between them is the usual cause of a "robot does not move" Nav2 run. Keep at least 2 m between mobile
robots and 1.5x reach between arms; use collision groups to separate fleets.

## Simulation time

- Isaac publishes `/clock`; every consumer needs `use_sim_time: true` (launch argument and
  parameter file). Mixed wall/sim time breaks TF, Nav2 and timers.
- Verify before any timed command: `ros2_live_probe.py clock-check` must report `advancing: true`.
  Frozen clock means paused timeline or no bridge graph.
- rclpy/rclcpp timers follow the node clock when `use_sim_time` is set; do not use wall sleeps to
  assert sim timing.

## Nav2

Needs `/odom`, `/tf` (odom -> base_link and map -> odom from localization), `/scan` or point cloud,
`/joint_states` when the controller uses it, and `/cmd_vel` subscription. Set `use_sim_time: true` in
`nav2_params.yaml`. Sample scenes: `/Isaac/Samples/ROS2/Scenario/carter_warehouse_navigation.usd`,
`iw_hub_warehouse_navigation.usd`, `hospital_scene.usd`, `office_scene.usd`. Do not enable Spin/BackUp
recovery behaviors on unvalidated hardware by default.

## MoveIt 2 and ros2_control

Installed in the image. Typical sim path: `ROS2SubscribeJointState` driven by a trajectory/joint
controller topic, `ROS2PublishJointState` back to `/joint_states`, TF from `ROS2PublishTransformTree`.
Check joint names, order and units against the URDF and message definition, not assumptions. Time
parameterize and collision-check plans before execution. For `ros2_control`, controller state and
hardware interface state are separate facts; read both.

## QoS on CycloneDDS

| Publisher | Subscriber | Result |
|---|---|---|
| RELIABLE | RELIABLE | OK |
| RELIABLE | BEST_EFFORT | OK |
| BEST_EFFORT | RELIABLE | **No data** (incompatible) |
| TRANSIENT_LOCAL | TRANSIENT_LOCAL (RELIABLE) | Late joiner gets last sample |
| TRANSIENT_LOCAL | VOLATILE | Connects, no retained sample |
| VOLATILE | TRANSIENT_LOCAL | Incompatible |
| BEST_EFFORT TRANSIENT_LOCAL | any | Cyclone and Fast DDS serve no past samples |

Sensor topics are usually BEST_EFFORT; subscribe with `qos_profile_sensor_data`. Compatible QoS does
not prove freshness. Use `ros2_live_probe.py qos-check --topic <t>`.

CycloneDDS binds `lo` in this Pod: discovery does not leave the Pod and multicast is not used outside.
Anything outside needs `ros-bridge`. Switch to `rmw_zenoh_cpp` only on request (`supervisorctl start
zenohd`) and relaunch every process with the same RMW.

## Bags

`ros2 bag record` uses MCAP by default on Jazzy. Pass topics with `--topics /a /b` (positional topics
are deprecated and removed later). Record `/clock`, `/tf`, `/tf_static`, commands and sensor topics for
any run you may need to replay with `--clock`.

## Isaac ROS workspaces

`IsaacSim-ros_workspaces` (`jazzy_ws`) is built natively when Jazzy is installed (the Pod has it),
otherwise by Docker. Custom-interface builds need Python 3.12 via `build_ros.sh` and apply only on
Ubuntu 22.04 hosts. Never install a public ROS distro or Docker automatically; building uses the
Pod's CPU limits.
