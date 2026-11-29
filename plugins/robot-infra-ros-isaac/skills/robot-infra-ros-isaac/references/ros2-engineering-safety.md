# ROS 2 engineering, motion safety, evidence

## Code hygiene (rclpy / ament_python)

- `setup.py` `data_files` must install every `launch/`, `config/`, `urdf/` directory the package uses;
  `package.xml` must declare every imported ROS package. A missing install rule works in source and
  fails after `colcon build`.
- Console script names must match launch `Node(executable=...)`; entry points must resolve.
- Do not wait synchronously inside callbacks. `rclpy.spin*`, `spin_until_future_complete` and
  `future.result()` in a subscription, timer or service callback block the executor. Use async calls,
  a separate callback group, and a `MultiThreadedExecutor` with enough workers when a wait is needed.
- Give every publisher and subscription an explicit QoS argument; match QoS to the data (sensor data
  BEST_EFFORT, state RELIABLE, latched config TRANSIENT_LOCAL on both ends).
- Launch files must forward `use_sim_time` into every node and included launch.
- Lifecycle: choose it from resource ownership and supervision, not by default. A destructor is not a
  crash-safety mechanism. If motion is possible require a downstream command timeout and an independent
  stop path.

## Message semantics

- `LaserScan.ranges`: values can be `inf` or `NaN`; honor `range_min`/`range_max` before use.
- `Imu`/`Odometry` covariance: first element `-1` means "not provided", not a number.
- `Image.step` includes row padding. Check `header.frame_id`, stamp, and units (SI) before use.
- `JointState`: match by name, never by index; order can differ between publishers.
- `Quaternion` order in ROS is `x, y, z, w`; Isaac Lab APIs use `w, x, y, z`. Convert explicitly.

## Runtime provenance

Source YAML is not proof of loaded parameters. Resolve the installed prefix (`ros2 pkg prefix`,
`AMENT_PREFIX_PATH`), launch overrides, live values (`ros2 param get`) and the owning process. A TF tree
that connects is not proof of fresh data or a single broadcaster; check `tf2_echo` age and
`ros2 topic info -v /tf` publisher count. Do not scan the whole repo or run unrelated commands because
ROS is mentioned.

## Live operations: resolve, act, verify

1. Resolve names and types from the graph (`ros2_live_probe.py snapshot`); use discovered names verbatim.
   Check `--help` of a tool before using a flag; never invent flags.
2. Act with the narrowest command. Each probe is bounded by a timeout so nothing blocks forever.
3. Verify the effect (odometry changed, `/clock` advanced, TF fresh). Report one line.

### Bounded motion

- Check the message structure first (`geometry_msgs/msg/Twist`). Clamp speeds to the robot's safety
  limits (`safe-move --max-linear`, `--max-angular`); keep durations short (<= 10 s here).
- Every motion sequence ends with an explicit zero command. For a timeout or error, stop first and
  diagnose after. Stop is routine and non-latching; an e-stop service is latching and only the operator
  releases it.
- One motion command at a time. Reconcile profile versus live graph differences; stop and report
  instead of guessing a replacement topic.
- Deceleration is physical: fast robots coast. Verify measured velocity returns to zero from odometry,
  not from the fact that a zero was published.
- In simulation confirm `/clock` advancing before timed moves.

## Trust boundaries

- `ros-bridge connect` to a physical robot or another user's Pod crosses a trust boundary. Always apply
  `--allow` with the minimum topics. Treat inbound data as untrusted.
- Command topics reaching hardware require explicit operator authorization, a restrained or
  low-energy setup, and an independent hardware stop. Authorization lets you attempt a bounded test;
  it is not evidence that the stop path works.
- `safe-move` refuses when a bridge to an external peer is active unless the operator passes
  `--allow-bridged-actuation`.

## Evidence levels and readiness

Use the L0-L6 ladder in `SKILL.md`. Passing software tests, even a successful sim, is not hardware
safety. Treat thresholds, latches and readiness flags as engineering decisions with a source and a clearing
condition; do not relax a gate because one run failed, and validate self-built diagnostics with a positive
control before trusting "nothing found".

## Sim-to-real checklist

Before calling a transfer step done:

- A deploy spec generated from the training environment exists and both runners load it.
- Exported model reproduces training actions on recorded observations.
- Joint sign, zero, limit, pose and IMU frame tests pass and are written down.
- Each gap source (latency, friction, actuator, sensor noise) has a measured value or is marked
  unknown and randomized wider; identified parameters reproduce a held-out log.
- The policy runs in a second simulator through the robot's real code path.
- E-stop tested this session; drive limits active.
- Each hardware stage has an MCAP bag, a note, and a go or no-go decision.

Randomization: narrow ranges around identified values; sample from saved nominal values every reset.
Gazebo, MuJoCo and Isaac solve contacts differently: do not expect identical contact behavior.

## Reporting

Use the four-line reporting shape in `SKILL.md`. Separate observation from hypothesis, name the exact
scope (which robot, which sim, which bag), and list unrun checks. Never report skipped, cancelled or
partial runs as passes.
