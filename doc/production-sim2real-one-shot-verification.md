# Production Sim-to-Real One-Shot Verification Report (`bob_arm6` / `robot-skill` v3.7.0)

## 1. Executive Summary

A 6-DOF industrial benchmark arm (`bob_arm6`) plus its brass calibration block fixture (`calib_block`) were built completely from scratch using parametric SI-unit **Bob v1.0.3** `.pipe` scripts (zero external premade models), processed through **Blender 4.5.17 LTS** (Smart UV + Cycles PBR texture bake + simplified convex hull collision export), converted into **REP-103 URDF + MoveIt 2 SRDF/YAML** with exact tetrahedral 3×3 inertials and concentrated harmonic-drive motor masses, and verified end-to-end inside **Isaac Sim 6.2 (Kit 110.4, RTX 4070 Ti SUPER, PhysX TGS)** and **ROS 2 Jazzy + MoveIt 2 `move_group`** across 3 self-iterations.

- **Iteration 4 Clean-Slate Result**: **100% PASS (`ok: true`)** across all 4 deterministic gates in **49 seconds** with **zero manual intervention** (`run_one_shot_pipeline.py --clean`).
- **Media footprint**: `doc/assets/bob-arm6-verification/` total **3.7 MB** (`gate3_gravity_hold.png`, `gate4_key_left.png`, `gate4_key_transit.png`, `gate4_key_right.png`, `gate4_closed_loop.mp4`, `gate4_closed_loop_preview.gif`).

## 2. Self-Iteration Root-Cause & Improvement Log

| Iteration | Failure / Issue Found | Root Cause | Permanent Fix (Scripts + `SKILL.md`) |
| --- | --- | --- | --- |
| **Iter 1** | `gate1_cad.py` emitted 6 material warnings | Custom material names (`ss304`, `dark_anodized`, `safety_orange`, `al6061`) are not built-in Bob v1.0.3 presets | Use built-in presets (`steel`, `aluminum`, `brass`) inside `.pipe`; keep exact engineering densities in `bob_arm6_spec.yaml` |
| **Iter 1** | `blender_bob_to_usd.py` crashed with `ModuleNotFoundError: yaml` | Blender 4.5 bundled Python does not ship `PyYAML` | Removed `import yaml`; consume `gate1_report.json` directly inside Blender |
| **Iter 1** | `launch-isaac-sim --python` hung > 125s | Running `SimulationApp(...)` inside `launch-isaac-sim --python` nests two Kit instances | Switched standalone scripts to `/opt/isaac-sim/python.sh` (startup dropped to **8.5 s**) |
| **Iter 1** | `add_default_ground_plane()` stalled 20s offline | Attempts S3 Nucleus asset fetch in Air-Gap mode | Replaced with local `UsdGeom.Cube` + `UsdPhysics.CollisionAPI` |
| **Iter 2** | `URDFCreateImportConfig` command missing | Removed legacy command API in Isaac Sim 6.2 | Migrated to `URDFImporter` / `URDFImporterConfig` (`isaacsim.asset.importer.urdf`) |
| **Iter 2** | Gate 3 visual QA showed links rotated 90° | Blender 4.5 `bpy.ops.wm.obj_export()` defaults to Y-up | Enforced `forward_axis="Y", up_axis="Z"` in `blender_bob_to_usd.py` |
| **Iter 2b (Audit)** | Gate 3 `HasAPI(DriveAPI)` missed; no `armature` | `URDFImporter` logs actuator created without gain params | Applied `DriveAPI.Apply(prim, "angular")`, `PhysxJointAPI` (`armature`), and post-reset `ArticulationController.set_gains()` (enforced `kp <= 1e5`) |
| **Iter 2b (Audit)** | Gate 4 lacked real MoveIt 2 `move_group` | Only published `/joint_command` directly | Upgraded `gate4_ros2_moveit.py` to launch `robot_state_publisher` + MoveIt 2 `move_group`, query `/compute_ik`, and execute OMPL `/move_action` via `FollowJointTrajectory` |
| **Iter 2b (Audit)** | `move_group` crashed on `qos_overrides./clock` | ROS 2 Jazzy `--params-file` race with `use_sim_time: true` | Set `use_sim_time: false` on `move_group` and stamped `/joint_states` with `node.get_clock().now().to_msg()` |
| **Iter 3** | Clean-slate `--clean` run | — | **All 4 Gates exited `0` (`ok: true`) on first shot in 40 s** |
| **Iter 4** | Duplicate Isaac Sim setup, missing pedestal collision-scene parity, `sim2real_hooks` encoder noise unwired | Scene/PBR/drive code duplicated across Gate 3/4; MoveIt 2 only knew `CentralPartition`; transit waypoint `1` had a pedestal in an earlier run | Extracted `isaac_scene_common.py`, added `gate4_station_indices: [0, 2, 3]` SSOT field, published 3 pedestal `CollisionObject`s to MoveIt 2, wired `EncoderNoiseInjector` + flush optical workcell baseplate |

## 3. Iteration 4 Quantitative Gate Results

### Gate 1 — CAD Watertightness, Topology & Exact 3×3 Inertials (`gate1_cad.py`)
- **Parts checked**: `8/8` (`base_link`, `shoulder_link`, `upper_arm_link`, `elbow_link`, `forearm_link`, `wrist_link`, `flange_link`, `calib_block`)
- **Watertight / Manifold**: `watertight == true`, `boundary_edges == 0`, `non_manifold_edges == 0`, `shell_count == 1` (all 8 parts)
- **Warnings**: `0`
- **Bbox envelope tolerance**: `<= 0.5 mm` (`glTF Y-up -> Blender Z-up` verified at **`0.0 mm`** error on all 8 parts)
- **Inertial tensors**: Exact tetrahedral divergence-theorem volume/CoM/3×3 tensor + real engineering densities + concentrated harmonic-drive masses; all pass symmetry, positive-definiteness, and triangle inequalities.

### Gate 2 — Kinematics & Inertia Static Audit (`gate2_kinematics_inertia.py`)
| Metric | Result | Threshold | Status |
| --- | --- | --- | --- |
| `check_urdf` | `ok: true` | exit `0` | PASS |
| Analytic DH vs URDF FK configs | `12 / 12` | `>= 1` | PASS |
| Max EE position error | **`4.93e-12 mm`** | `< 0.5 mm` | PASS |
| Max EE orientation error | **`8.37e-6 deg`** | `< 0.05 deg` | PASS |
| Home-pose min 3D capsule clearance | **`50.0 mm`** | `>= 3.0 mm` | PASS |

### Gate 3 — Isaac Sim 6.2 PhysX TGS Stability (`gate3_isaac_physics.py`)
| Metric | Result | Threshold | Status |
| --- | --- | --- | --- |
| Finite PD `kp` (`applied_kps`) | `[3200, 6500, 4800, 1600, 1200, 800]` | all `<= 1e5` | PASS |
| Rotor `armature` (`applied_armatures`) | `[0.08, 0.12, 0.08, 0.04, 0.03, 0.02]` | all `> 0` | PASS |
| Gravity-hold duration (`240 Hz`, TGS) | `5.0 s` (`1200` steps) | `>= 5.0 s` | PASS |
| Steady-state max joint droop (J2) | **`0.421 deg`** | `< 0.5 deg` | PASS |
| Last-1s jitter std | **`0.000016 deg`** | `< 0.05 deg` | PASS |
| Calibration block penetration | **`0.000016 mm`** | `< 3.0 mm` | PASS |

| **Gate 4** | Real MoveIt 2 + ROS 2 Jazzy Closed-Loop (`gate4_isaac_ros2_sim.py` + `gate4_ros2_moveit.py`) |
| --- | --- |
| `/compute_ik` success rate | **`4 / 4 (100%)`** |
| OMPL RRTConnect `/move_action` | **`4 / 4 (100%)`** (`15 / 15 / 15 / 11` waypoints) |
| Pedestal `CollisionObject` SSOT parity | **`3`** (`gate4_station_indices: [0, 2, 3]`) |
| Min 3D obstacle clearance (`CentralPartition`) | **`131.64 mm`** (`> 5.0 mm`) |
| Sim-to-Real hooks active | `latency=1 step`, `enc_noise=0.0001 rad`, `17-bit` |
| Closed-loop Joint RMSE | **`0.00366 rad`** (`< 0.05 rad`) |
| Peak effort saturation ratio | **`0.604`** (`< 0.90`) |
| EE position errors (4 targets) | `1.80`, `2.42`, `3.66`, `3.61 mm` |
| Simulation time / RTX frames | `26.05 s` / `360` (`1280x720`, 20 fps) |
| Zero-skipped Pod unit tests (`numpy` enabled) | **`77 / 77 OK (0 skipped)`** |

### v3.7.0 New Gate Checks (Live in `alice` Pod)
- **`printable_cad_gate.py --units m --strict-codesign`** (`calib_block.stl` + `bundle.json` emit/validate): **`passed: true`**, `bbox_mm: {dx: 80.0, dy: 80.0, dz: 80.0}`, `bed_contact_area_mm2: 6399.9997`, `overhang_ratio_pct: 0.0`.
- **`codesign_eval_gate.py`**: `validate-manifest` (`valid: true`, `total_stall_current_a: 8.0 A`), `autopsy` (`hardware_gap: 1`, `workspace_limit: 1`, `camera_gap: 1`, `skill_gap: 7`), paired CRN `compare` (`decision: "ADOPT"`, exact two-sided McNemar `p = 0.001953`).
- **`workcell_calibration_gate.py`**: `validate-cal` (`Verdict: PASS`, `reproj_rmse: 1.800 -> 0.450 px`), `check-sweep-safety` (`Verdict: PASS`).

## 4. Visual Evidence (Real Isaac Sim 6.2 RTX Renders)

- Gate 3 (5s cantilevered gravity-hold with finite PD/`armature` + resting calibration block):
  ![Gate 3 Gravity Hold](assets/bob-arm6-verification/gate3_gravity_hold.png)
- Gate 4 (Left Red pick pedestal):
  ![Gate 4 Key Left](assets/bob-arm6-verification/gate4_key_left.png)
- Gate 4 (High safe transit arc over crimson `CentralPartition`):
  ![Gate 4 Key Transit](assets/bob-arm6-verification/gate4_key_transit.png)
- Gate 4 (Right Emerald place pedestal):
  ![Gate 4 Key Right](assets/bob-arm6-verification/gate4_key_right.png)
- Preview GIF (1.2 MB):
  ![Gate 4 Preview GIF](assets/bob-arm6-verification/gate4_closed_loop_preview.gif)
- Full H.264 MP4 (387 KB): [gate4_closed_loop.mp4](assets/bob-arm6-verification/gate4_closed_loop.mp4)

## 5. Sim-to-Real Real-Hardware SysID Calibration Checklist

Before deploying trained policies or motion plans to physical hardware:
1. **Joint Zero-Offset & DH Calibration**: Measure EE pose across `>= 12` laser-tracker / probe targets and fit residual `theta0`, `a`, `d` offsets.
2. **Stribeck Friction & Damping ID**: Run slow constant-velocity sinusoidal sweeps per joint to fit Coulomb (`Fc`), viscous (`b`), and static (`Fs`) friction.
3. **Payload & Inertia Residual Check**: Compare commanded motor current (`tau = K_t * I`) against inverse-dynamics torque predicted from `inertials.json` to detect unmodeled cable harnesses or mounting brackets.
4. **Control Latency Loopback**: Measure round-trip fieldbus + servo delay (ms) and configure `ControlLatencyBuffer` in `sim2real_hooks.py`.
5. **Camera Hand-Eye Calibration**: Run Tsai-Lenz / Park-Martin calibration and inject measured residual uncertainty into `CameraCalibrationPerturber` for visual Domain Randomization.
