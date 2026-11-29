---
name: isaac-sim-workflow-qa
description: >-
  Build, iterate and QA an Isaac Sim 6.x (Kit 110) scene or standalone script in the robot-infra Pod:
  scene and PhysicsScene setup, URDF/XACRO/MJCF to USD, RTX camera/LiDAR/IMU sensors, Replicator SDG,
  OmniGraph ROS 2 publishers, live python_server iteration, headless capture, and delivery
  validation (no black frames, no deprecated omni.isaac, offline assets). 中文觸發: 建立 Isaac Sim
  場景、匯入機器人、模擬腳本、感測器、合成資料、截圖驗證. Not for operating a live ROS 2 graph
  (use ros2-bridge-ops) or for non-Isaac work.
---

# Isaac Sim workflow and QA

Prerequisites and invariants are in the plugin rules and in the `robot-infra-ros-isaac` skill. Open
its references only when needed:
[isaac-sim-kit110.md](../robot-infra-ros-isaac/references/isaac-sim-kit110.md),
[robot-infra-env.md](../robot-infra-ros-isaac/references/robot-infra-env.md),
[troubleshooting-qa.md](../robot-infra-ros-isaac/references/troubleshooting-qa.md).

## 1. Scope the deliverable (only if undefined)

State in one block: artifact (script, scene, PNG, video), the claim it proves, fixed assets/APIs,
success evidence, unacceptable shortcuts. If the user said to assume, record assumptions in the
handoff and continue. Ask only for a hard blocker. Turn each user correction into a measurable gate.

## 2. Preflight

```bash
python3 ../robot-infra-ros-isaac/scripts/env_preflight.py --pretty
```

Resolve every `error` first (no `+gfx` slice, no Vulkan NVIDIA, `/dev/shm` full). Note whether
`/opt/isaac-sim-assets` is present; without it assets must be local files.

## 3. Build in verified increments

Order: assets -> physics -> sensors -> bridge -> render. Verify each alone, then combine; every
failure should have one new variable.

| Stage | Done when |
|---|---|
| Import | USD loads, no missing references, prim count fits the MIG slice |
| Physics | `PhysicsScene` exists, robot holds pose 200 frames, velocities finite |
| Sensors | one frame of non-zero data (depth > 0, point cloud non-empty, IMU gravity) |
| Bridge | `/clock` advances (`ros2_live_probe.py clock-check`), expected topics listed |
| Render | lit frame inspected (not black), warm-up done |

Templates (read, copy, adapt; do not edit in place):

- [standalone_ros2_sim.py](./examples/standalone_ros2_sim.py): read-only-PVC-safe standalone with
  physics, lights, play-gated `/clock`, optional frame capture, SIGALRM close guard.
- [multi_robot_ros2_bridge.py](./examples/multi_robot_ros2_bridge.py): namespaced per-robot
  odometry/TF/joint-state/cmd_vel graphs plus a shared clock. Confirm attribute names live first.

Both are unrun in the authoring environment; treat them as L0-L1 until you run them in the Pod.

## 4. Live iteration

```bash
launch-isaac-sim --headless --enable isaacsim.code_editor.python_server   # leave running
python3 ../robot-infra-ros-isaac/scripts/isaac_remote_client.py health
python3 ../robot-infra-ros-isaac/scripts/isaac_remote_client.py eval --file my_scene.py
python3 ../robot-infra-ros-isaac/scripts/isaac_remote_client.py stage-info
python3 ../robot-infra-ros-isaac/scripts/isaac_remote_client.py sim-control --action play
python3 ../robot-infra-ros-isaac/scripts/isaac_remote_client.py screenshot --out "$HOME/isaac_outputs/f.png"
```

- The server is loopback only and runs arbitrary Python; never expose the port.
- If `health` fails, say workflow validation is blocked; do not silently fall back to repeated cold
  `SimulationApp` launches.
- After a crashed snippet the server can wedge; restart Isaac Sim.
- Finish with a standalone script run through `launch-isaac-sim --python` for handoff.

## 5. Sensors, assets, SDG notes

- Mount sensors under robot links (`<link>/sensor_mount`); RTX sensors need render products; physics
  sensors need the timeline playing.
- Replicator: attach annotators before `rep.orchestrator.run()`, isolate randomizers with
  `rep.new_layer()`, sample from nominal values on every reset.
- Assets: `get_assets_root_path()` only; never `s3://`. XACRO: import from the running
  `robot_state_publisher` or run `xacro` first.

## 6. QA gate

```bash
python3 ../robot-infra-ros-isaac/scripts/validate_isaac_ros.py --script my_sim.py
python3 ../robot-infra-ros-isaac/scripts/validate_isaac_ros.py --image "$HOME/isaac_outputs/frame.png"
```

Then inspect the frame yourself (first, middle, last for video). Reject black frames, missing assets,
occluded subjects, unreadable scale, and render warm-up frames. Confirm the sim ran >= 3 s of physics
and nothing was teleported or pose-written when the claim is physical. Keep the full render and a
`WORKLOG.md` of iterations.

## 7. Hand off

Report with the four-line shape from the primary skill, naming the verification level reached
(L0-L3) and anything not run (for example, never executed on the GPU). Record user corrections and
reusable lessons in the relevant skill file only if the user authorizes edits.
