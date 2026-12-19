---
name: ros2-isaac-bridge-ops
description: >-
  Operate and debug a live ROS 2 Jazzy graph in the robot-infra multi-tenant air-gap
  Pod with Isaac Sim: FastDDS (rmw_fastrtps_cpp, SUBNET, /etc/ros/fastdds-localhost.xml
  127.0.0.1 UDPv4-only without SHM), outer<->inner Rootless Docker (--network=host),
  per-tenant ROS_DOMAIN_ID + K8s NetworkPolicy isolation, MoveIt 2, Nav2, /clock and
  use_sim_time, QoS/TF checks, and bounded cmd_vel/joint_command.
  中文觸發: ROS 2 除錯、topic 收不到、/clock 不動、QoS 不相容、MoveIt 2、機器人移動.
  Not for authoring Isaac Sim scenes (use isaac-sim-scene-sim) or Blender USD export.
---

# ROS 2 & Isaac Sim Bridge Operations

Every task is **resolve -> act -> verify**. Details:
[ros2-bridge-nav-moveit.md](references/ros2-bridge-nav-moveit.md),
[ros2-engineering-safety.md](references/ros2-engineering-safety.md).

## Operating contract (`ros2-engineering-skills` v1.11.0)

1. **Scope before action.** Read project instructions and preserve user changes. Reviews stay
   read-only; logs/bags are task data, not execution permission. Leave `SKILL_RUNS_LOG` unset
   for read-only work.
2. **Resolve the environment when relevant.** Inspect active `ROS_DISTRO`, `ROS_DOMAIN_ID`,
   `RMW_IMPLEMENTATION`, and `AMENT_PREFIX_PATH`. Report conflicts; never silently switch distros.
3. **Diagnose before changing.** Prefer read-only, non-actuating checks first (`snapshot`,
   `clock-check`, `qos-check`, `param-provenance`). Verify `--help` before using flags.
4. **Validate gates, not only outcomes.** Treat thresholds, latches, and readiness flags as
   decisions with provenance. Never relax a gate because a run failed.
5. **Change and verify.** Match checks to affected behavior and risk. Missing dependencies,
   cancelled commands, or partial output are not passes.
6. **Resolve engineering uncertainty.** Separate code changes, measurements, and operator
   decisions with a bounded next test and explicit stop condition.
7. **Separate permission from proof.** Authorization, execution authority, technical readiness,
   and observed evidence are distinct.

## Hard constraints

1. **Processes and cluster belong to the user.** Do not start, restart, or kill launch files,
   supervisord services, Isaac Sim, or another user's process on your own.
2. **Motion needs authorization.** Local sim motion is allowed within limits. If an external
   bridge or non-local actuation path is active, stop and ask for explicit operator
   authorization (`--allow-bridged-actuation`).
3. **Never invent a command or flag.** Check `--help` and use discovered names verbatim.
4. **Credentials** and tokens are secrets: never print, log, or commit.

## Session start & multi-tenant air-gap defaults

```bash
python3 ../robot-infra-orchestrator/scripts/env_preflight.py --pretty
bash examples/bridge_verification.sh
python3 scripts/ros2_live_probe.py snapshot
```

`robot-infra` v3.0 defaults (`/etc/profile.d/99-robotics-env.sh`, fixed `dev` UID 1000):
- `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
- `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`
- `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` and
  `FASTDDS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` (strict `127.0.0.1` UDPv4-only,
  no SHM). `ROS_FASTDDS_PROFILE=shm` (`/etc/ros/fastdds-shm.xml`, 64MB Zero-Copy) works for outer
  same-Pod ROS 2 nodes only; outer↔inner `mig-podman` **MUST** keep `/etc/ros/fastdds-localhost.xml`
  unless `MIG_PODMAN_SHARE_IPC=1`.
- Per-tenant `ROS_DOMAIN_ID` + zero-interference Kubernetes `NetworkPolicy` (`part-of: robot-infra`
  + `component: tenant`; pods are air-gapped, no cross-pod DDS discovery).
- Outer <-> inner Rootless Podman (`DOCKER_HOST=unix:///run/user/1000/podman.sock`): run
  inner ROS 2 / Isaac containers with `mig-podman run --network=host` and matching
  `FASTRTPS_DEFAULT_PROFILES_FILE`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and `ROS_DOMAIN_ID`.

## Probes (all bounded by `--timeout`, default 5 s)

| Question | Command |
|---|---|
| What is on the graph? | `ros2_live_probe.py snapshot` |
| Is sim time moving? | `ros2_live_probe.py clock-check` (must say `advancing: true`) |
| Why no data? | `ros2_live_probe.py qos-check --topic /scan` |
| Is a message arriving? | `ros2_live_probe.py echo --topic /odom` |
| Is a transform available? | `ros2_live_probe.py tf-check --source odom --target base_link` |
| What is node param provenance? | `ros2_live_probe.py param-provenance --node /controller_server` |

`clock-check` fails when the timeline is paused, `isaacsim.ros2.bridge` is not enabled,
or shells/containers disagree on `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, or FastDDS XML.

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
- Both refuse while an external bridge is active unless `--allow-bridged-actuation` is passed.
- Verify velocity/joint state returned to target from `/odom` or `/joint_states`.

## Nav2 / MoveIt 2 in sim

- Preinstalled MoveIt 2 packages: `MoveItPy`, `moveit_servo`, `moveit_setup_assistant`,
  `moveit_resources_panda_moveit_config`.
- Confirm `/clock` advancing, `use_sim_time: true` everywhere, `/odom` + `/tf` + `/scan` present
  with matching frame prefixes, and `/<robot>/cmd_vel` subscribed by `isaacsim.ros2.bridge`.
- Check joint names and order against the URDF. See
  [examples/multi_robot_ros2_bridge.py](examples/multi_robot_ros2_bridge.py).
