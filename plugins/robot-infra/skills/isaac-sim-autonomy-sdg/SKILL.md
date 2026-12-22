---
name: isaac-sim-autonomy-sdg
description: >-
  Configure Isaac Sim 6.x (Kit 110) sensors (RTX camera, LiDAR, IMU), Replicator synthetic data
  generation (SDG), robot navigation, and manipulation/IK in the robot-infra Pod. Covers
  sensor mounting, render products, Replicator RGB/depth annotators, BasicWriter, occupancy maps,
  and motion generation. 中文觸發: 感測器、相機、光達、IMU、合成資料、Replicator、導航、機械臂運動規劃.
  Not for basic scene/physics/rendering setup (use isaac-sim-scene-sim) or live ROS 2 graph ops
  (use ros2-isaac-bridge-ops).
---

# Isaac Sim Autonomy, Sensors & SDG

Prerequisites and Pod environment invariants are in
[robot-infra-v6-env.md](../robot-infra-orchestrator/references/robot-infra-v6-env.md) and
[troubleshooting-qa.md](../robot-infra-troubleshooting/references/troubleshooting-qa.md).

## 1. Preflight

```bash
python3 ../robot-infra-orchestrator/scripts/env_preflight.py --pretty
```

Confirm `+gfx` MIG slice, NVIDIA Vulkan ICD, and `isaac-assets-rox` at `/opt/isaac-assets`
(`ISAACSIM_ASSET_ROOT`); in air-gap, never use `s3://` or `omniverse://`, and point any VLM
captioning (`vlm-scene-captioning`) at an internal/local VLM endpoint.

## 2. Sensors & Synthetic Data Generation (SDG)

See [sensors-and-sdg.md](./references/sensors-and-sdg.md) for full patterns:
- **Mount sensors under robot links** (`<link>/sensor_mount`), never at `/World` root if moving.
- **RTX sensors** (Camera, RTX LiDAR) require a render product (`rep.create.render_product(...)`).
- **Physics sensors** (IMU, Contact) require the timeline playing (`timeline.play()`).
- **Replicator SDG**:
  - Attach annotators (`rgb`, `distance_to_image_plane`, `bounding_box_2d_tight`) **before**
    `rep.orchestrator.run()` / `rep.orchestrator.step()`.
  - Isolate randomizers inside `with rep.new_layer():`.
  - Sample from nominal values on every reset; never accumulate deltas.

Template (read, copy, adapt; do not edit in place):
- [headless_sdg_capture.py](./examples/headless_sdg_capture.py): RO-PVC-safe headless Replicator
  RGB annotator capture with `DomeLight` + `DistantLight`, `RayTracedLighting` + ACES `op=4`,
  and `SIGALRM` close guard.

## 3. Navigation & Manipulation

See [navigation-and-manipulation.md](./references/navigation-and-manipulation.md) for:
- **Navigation**: Occupancy map generation, NavMesh / `navigation-primitives`, and `MobilityGen`
  for mobile-robot trajectory/SDG data.
- **Manipulation & IK**: `isaacsim.robot_motion.motion_generation` (Lula / RMPflow / Curobo) and
  articulation joint-target control.

## 3.5 Single-Sheet ChArUco Workcell Calibration

Follow the four-stage flow in [workcell-charuco-calibration.md](./references/workcell-charuco-calibration.md):
**Zero-Motion `discover` → World-Only `wave-calibrate` → Safety-Gated `sweep-capture` → Offline Solve + `overlay_<cam>.png` QA**.

```bash
python3 scripts/workcell_calibration_gate.py check-sweep-safety ~/isaac_outputs/calibration/sweep_plan.json
python3 scripts/workcell_calibration_gate.py validate-cal ~/isaac_outputs/calibration/.robot_calibration.json \
  --report-md ~/isaac_outputs/calibration/report.md
```

## 4. QA Gate

```bash
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --script my_sdg.py
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --image "$HOME/isaac_outputs/sdg_rgb.png"
```

Inspect captured RGB/depth outputs: verify non-black frames, non-zero depth, non-empty LiDAR
point clouds, and valid IMU gravity vector before handoff.
