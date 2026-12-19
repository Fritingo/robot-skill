# ROS 2 Engineering, Motion Safety, and Evidence (`ros2-engineering-skills` v1.11.0)

## 7-clause operating contract

1. **Scope before action:** preserve user changes; reviews stay read-only; leave `SKILL_RUNS_LOG` unset for read-only work.
2. **Resolve the environment when relevant:** inspect active `ROS_DISTRO`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, and `AMENT_PREFIX_PATH`.
3. **Diagnose before changing:** prefer read-only checks (`snapshot`, `clock-check`, `qos-check`, `param-provenance`).
4. **Validate gates, not only outcomes:** never relax a gate because a run failed; record provenance.
5. **Change and verify:** match checks to risk; missing deps, cancelled commands, or partial output are not passes.
6. **Resolve engineering uncertainty:** separate code changes, measurements, and operator decisions with a bounded next test.
7. **Separate permission from proof:** authorization, execution authority, technical readiness, and observed evidence are distinct.

## Static workspace, launch, and QoS audit rules

- `setup.py` `data_files` must install every `launch/`, `config/`, `urdf/` directory; `package.xml` must declare every imported ROS package.
- Console script names must match launch `Node(executable=...)`; entry points must resolve.
- **Callback waits & `rclpy.Future.result()` nuance:** do not wait synchronously inside callbacks (`rclpy.spin*`, `spin_until_future_complete`, or `future.result()` in a subscription/timer/service callback blocks the executor). Do not call `rclpy.Future.result()` a blocking wait; verify the actual client-library API and use async callbacks or a separate callback group with `MultiThreadedExecutor`.
- Give every publisher and subscription an explicit QoS argument (`BEST_EFFORT` for sensors, `RELIABLE` for state, `TRANSIENT_LOCAL` on both ends for latched config).
- Launch files must forward `use_sim_time` into every node and included launch.
- Lifecycle: choose from resource ownership and supervision, not by default. A destructor is not a crash-safety mechanism.

## Gate provenance

Treat thresholds, latches, and readiness flags as engineering decisions with provenance:

```text
Gate:
Purpose:
Source:
Measured quantity:
Measurement uncertainty:
System/error-budget relationship:
Clear or transition condition:
Change owner / version:
```

| Gate class | Typical source | Default treatment |
|---|---|---|
| External hard requirement | Vendor limit, interface contract, regulation | Do not change without authoritative source |
| Safety requirement | Hazard analysis, safety architecture | Change only with hazard review & regression evidence |
| Operational limit | Measured platform performance + margin | Recalculate from evidence when envelope changes |
| Diagnostic heuristic | Internal warning threshold | Useful evidence, not a safety limit |
| Commissioning threshold | Initial bringup acceptance rule | Record scope, uncertainty, and retirement rule |
| Legacy/unknown | Unexplained constant | Find provenance before treating as authoritative |

## Runtime provenance

Source YAML is not proof of loaded parameters. Resolve:
- Installed prefix (`ros2 pkg prefix`, `AMENT_PREFIX_PATH`)
- Active env (`ROS_DISTRO`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, `FASTRTPS_DEFAULT_PROFILES_FILE`)
- Live values (`ros2_live_probe.py param-provenance --node <node>` or `ros2 param get`)
- Owning process and TF broadcaster count (`ros2 topic info -v /tf`)

## Multi-tenant air-gap NetworkPolicy boundaries

- Each tenant pod is isolated by zero-interference Kubernetes `NetworkPolicy` (`app.kubernetes.io/part-of: robot-infra` + `app.kubernetes.io/component: tenant`) and a dedicated `ROS_DOMAIN_ID`, with FastDDS restricted to `127.0.0.1` UDPv4-only (`/etc/ros/fastdds-localhost.xml`).
- External bridges or non-local actuation paths cross a trust boundary: `safe-move` and `joint-cmd` refuse while an external bridge is active unless `--allow-bridged-actuation` is passed with explicit operator authorization.

## Verification levels (L0–L6)

| Level | Scope |
|---|---|
| L0 | Static/syntax/schema/package audit (no live graph) |
| L1 | Unit tests & dry-run probe validation |
| L2 | Single-node or isolated sim component test |
| L3 | Integrated sim graph (`/clock` advancing, TF/QoS/Nav2/MoveIt 2) |
| L4 | Hardware-in-the-loop / restrained bench test (operator-authorized) |
| L5 | Supervised field/arena test with independent e-stop |
| L6 | Operational duty-cycle validation |

## Sim-to-real checklist

- Deploy spec generated from training env exists and both runners load it.
- Exported model reproduces training actions on recorded observations.
- Joint sign, zero, limit, pose, and IMU frame tests pass (`Quaternion`: ROS `x,y,z,w` vs Isaac Lab `w,x,y,z`).
- Gap sources (latency, friction, actuator, sensor noise) measured or marked unknown and randomized wider.
- Policy runs in a second simulator through the robot's real code path.
- E-stop tested this session; drive limits active; MCAP bag + go/no-go recorded per stage.
