---
name: ros2-isaac-bridge-ops
description: >-
  Operate and debug a live ROS 2 Jazzy graph in the robot-infra v6 Pod with Isaac Sim 6.0:
  FastDDS / CycloneDDS on lo, inner mig-podman containers, cross-Pod ros-bridge (zenoh WSS),
  /clock and use_sim_time, QoS/TF checks, Nav2/MoveIt 2 sim runs, and bounded cmd_vel/joint_command.
  中文觸發: ROS 2 除錯、topic 收不到、/clock 不動、跨 Pod 橋接、ros-bridge、QoS 不相容、機器人移動.
  Not for authoring Isaac Sim scenes (use isaac-sim-usd-authoring) or Blender USD export.
---

# ROS 2 & Isaac Sim Bridge Operations

Every task is **resolve -> act -> verify**. Details:
[robot-infra-v6-env.md](../robot-infra-orchestrator/references/robot-infra-v6-env.md),
[ros2-bridge-nav-moveit.md](references/ros2-bridge-nav-moveit.md),
[ros2-engineering-safety.md](references/ros2-engineering-safety.md),
[troubleshooting-qa.md](../robot-infra-troubleshooting/references/troubleshooting-qa.md).

## Hard constraints

1. **Processes and cluster belong to the user.** Do not start, restart, or kill `ros-bridge`,
   launch files, supervisord services, Isaac Sim, or another user's process on your own.
   Reading (`ros-bridge status`, `supervisorctl status`, `ros2 node list`) is fine.
2. **Motion needs authorization.** Simulation motion on a local topic is allowed within limits.
   If `ros-bridge connect|hub` is active, treat command topics as live hardware or another user's
   Pod: stop and ask for explicit operator authorization first (`--allow-bridged-actuation`).
3. **Never invent a command or flag.** Check `--help` and use discovered names verbatim.
4. **Credentials** (`-u`, `ROS_BRIDGE_AUTH`, Basic Auth) are secrets: never print, log, or commit.

## Session start

```bash
python3 ../robot-infra-orchestrator/scripts/env_preflight.py --pretty
bash examples/bridge_verification.sh
python3 scripts/ros2_live_probe.py snapshot
```

v6 defaults: `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (or `rmw_cyclonedds_cpp`),
`FASTRTPS_DEFAULT_PROFILES_FILE` / `FASTDDS_DEFAULT_PROFILES_FILE` (loopback + SHM),
`CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml` (`lo`), `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`,
and unique `ROS_DOMAIN_ID`. Every shell and process must agree on RMW, domain, and discovery XML.

## Probes (all bounded by `--timeout`, default 5 s)

| Question | Command |
|---|---|
| What is on the graph? | `ros2_live_probe.py snapshot` |
| Is sim time moving? | `ros2_live_probe.py clock-check` (must say `advancing: true`) |
| Why no data? | `ros2_live_probe.py qos-check --topic /scan` |
| Is a message arriving? | `ros2_live_probe.py echo --topic /odom` |
| Is a transform available? | `ros2_live_probe.py tf-check --source odom --target base_link` |

`clock-check` fails when the timeline is paused, `ISAAC_ENABLE_ROS2_BRIDGE=1` is not set,
or shells disagree on domain/RMW. Fix environment in the parent shell and relaunch.

## Cross-Pod and robot bridging

1. Peer serves: `ros-bridge serve --allow "<regex>"` (`wss://<user>.selkies.local/zenoh`).
2. Consumer connects: `ros-bridge connect wss://<peer>/zenoh -u <user>:<pass> -k --allow "<regex>"`
   or `ros-bridge hub` when `ROS_BRIDGE_HUB_*` is injected.
3. Verify with `ros-bridge status`, `ros-bridge logs`, then `snapshot` on both sides.
   Ports: 7447 (router), 7448 (WSS proxy), 7449 (local tunnel). Always pass a narrow `--allow` regex.

## Bounded motion (`cmd_vel` and `joint_command`)

```bash
python3 scripts/ros2_live_probe.py clock-check
python3 scripts/ros2_live_probe.py safe-move --topic /cmd_vel \
    --linear-x 0.2 --angular-z 0.0 --duration 2 --max-linear 0.5 --max-angular 1.0 --dry-run
python3 scripts/ros2_live_probe.py stop --topic /cmd_vel
python3 scripts/ros2_live_probe.py joint-cmd --topic /joint_command \
    --names joint_1,joint_2 --positions 0.2,-0.2 --dry-run
```

- `safe-move` always publishes a final zero `Twist`; `joint-cmd` publishes bounded `JointState`.
- Both refuse while an external `ros-bridge` is active unless `--allow-bridged-actuation` is passed.
- Verify velocity/joint state returned to target from `/odom` or `/joint_states`.

## Nav2 / MoveIt 2 in sim

Confirm `/clock` advancing, `use_sim_time: true` everywhere, `/odom` + `/tf` + `/scan` present with
matching frame prefixes, and `/<robot>/cmd_vel` subscribed by the sim. Check joint names and order
against the URDF. See [examples/multi_robot_ros2_bridge.py](examples/multi_robot_ros2_bridge.py).
