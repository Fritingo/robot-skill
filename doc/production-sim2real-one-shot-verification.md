# Production Sim-to-Real One-Shot Verification Report (`bob_arm6` / `robot-skill` v3.6.0)

## 1. Executive Summary

A 6-DOF industrial benchmark arm (`bob_arm6`) was built completely from scratch using parametric SI-unit **Bob v1.0.3** `.pipe` scripts (zero external premade models), processed through **Blender 4.5.17 LTS** (Smart UV + Cycles PBR texture bake + simplified convex hull collision export), converted into **REP-103 URDF + MoveIt 2 SRDF/YAML** with exact tetrahedral 3×3 inertials and concentrated harmonic-drive motor masses, and verified end-to-end inside **Isaac Sim 6.2 (Kit 110.4, RTX 4070 Ti SUPER, PhysX TGS)** and **ROS 2 Jazzy** across 3 self-iterations.

- **Iteration 3 Clean-Slate Result**: **100% PASS (`ok: true`)** across all 4 deterministic gates in **44 seconds** with **zero manual intervention** (`run_one_shot_pipeline.py --clean`).
- **Media footprint**: `doc/assets/bob-arm6-verification/` total **972 KB** (`gate3_gravity_hold.png`, `frame_0060.png`, `frame_0120.png`, `gate4_closed_loop.mp4`, `gate4_closed_loop_preview.gif`).

## 2. Self-Iteration Root-Cause & Improvement Log

| Iteration | Failure / Issue Found | Root Cause | Permanent Fix (Scripts + `SKILL.md`) |
| --- | --- | --- | --- |
| **Iter 1** | `gate1_cad.py` emitted 6 material warnings | Custom material names (`ss304`, `dark_anodized`, `safety_orange`, `al6061`) are not built-in Bob v1.0.3 presets | Use built-in presets (`steel`, `aluminum`, `brass`) inside `.pipe`; keep exact engineering densities in `bob_arm6_spec.yaml` |
| **Iter 1** | `blender_bob_to_usd.py` crashed with `ModuleNotFoundError: yaml` | Blender 4.5 bundled Python does not ship `PyYAML` | Removed `import yaml`; consume `gate1_report.json` directly inside Blender |
| **Iter 1** | `launch-isaac-sim --python` hung > 125s | Running `SimulationApp(...)` inside `launch-isaac-sim --python` nests two Kit instances | Switched standalone scripts to `/opt/isaac-sim/python.sh` (startup dropped to **8.5 s**) |
| **Iter 1** | `add_default_ground_plane()` stalled 20s offline | Attempts S3 Nucleus asset fetch in Air-Gap mode | Replaced with local `UsdGeom.Cube` + `UsdPhysics.CollisionAPI` |
| **Iter 2** | `URDFCreateImportConfig` command missing | Removed legacy command API in Isaac Sim 6.2 | Migrated to `URDFImporter` / `URDFImporterConfig` (`isaacsim.asset.importer.urdf`) |
| **Iter 2** | Gate 3 visual QA showed links rotated 90° | Blender 4.5 `bpy.ops.wm.obj_export()` defaults to Y-up | Enforced `forward_axis="Y", up_axis="Z"` in `blender_bob_to_usd.py` |
| **Iter 2** | Gate 4 peak effort saturation `0.9997 >= 0.95` | 40-step ramp induced transient acceleration torque spike | Increased minimum-jerk smoothstep ramp to **80 steps** in `gate4_ros2_moveit.py` (peak dropped to **0.778**) |
| **Iter 3** | Clean-slate `--clean` run | — | **All 4 Gates exited `0` (`ok: true`) on first shot in 44 s** |

## 3. Iteration 3 Quantitative Gate Results

### Gate 1 — CAD Watertightness, Topology & Exact 3×3 Inertials (`gate1_cad.py`)
- **Parts checked**: `7/7` (`base_link`, `shoulder_link`, `upper_arm_link`, `elbow_link`, `forearm_link`, `wrist_link`, `flange_link`)
- **Watertight / Manifold**: `watertight == true`, `boundary_edges == 0`, `non_manifold_edges == 0`, `shell_count == 1` (all 7 parts)
- **Warnings**: `0`
- **Bbox envelope tolerance**: `<= 0.5 mm` (`glTF Y-up -> Blender Z-up` verified at **`0.0 mm`** error on all 7 links)
- **Inertial tensors**: Exact tetrahedral divergence-theorem volume/CoM/3×3 tensor + real engineering densities (`ss304=7930`, `al6061=2700`, `cfrp=1600`, `brass=8500 kg/m³`) + concentrated harmonic-drive masses; all pass symmetry, positive-definiteness, and triangle inequalities.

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
| Gravity-hold duration (`240 Hz`, TGS) | `5.0 s` (`1200` steps) | `>= 5.0 s` | PASS |
| Steady-state max joint droop | **`0.0038 deg`** | `< 0.5 deg` | PASS |
| Last-1s jitter std | **`0.000018 deg`** | `< 0.05 deg` | PASS |
| Calibration block penetration | **`0.000016 mm`** | `< 3.0 mm` | PASS |
| Calibration block max rebound `vz` | **`-0.000005 m/s`** | `< 0.25 m/s` | PASS |

### Gate 4 — ROS 2 Jazzy Closed-Loop Tracking (`gate4_isaac_ros2_sim.py` + `gate4_ros2_moveit.py`)
| Metric | Result | Threshold | Status |
| --- | --- | --- | --- |
| Targets executed | **`4 / 4`** | `>= 4` | PASS |
| Max final joint error across targets | **`0.000048 rad`** | `< 0.05 rad` | PASS |
| Closed-loop Joint RMSE | **`0.00251 rad`** | `< 0.08 rad` | PASS |
| Peak effort saturation ratio | **`0.778`** | `< 0.95` | PASS |
| Captured RTX frames | `160` (`1280x720`, 20 fps) | `>= 5` | PASS |

## 4. Visual Evidence (Real Isaac Sim 6.2 RTX Renders)

- Gate 3 (5s cantilevered gravity-hold + resting calibration block):
  ![Gate 3 Gravity Hold](assets/bob-arm6-verification/gate3_gravity_hold.png)
- Gate 4 (ROS 2 Jazzy closed-loop frame 60):
  ![Gate 4 Frame 60](assets/bob-arm6-verification/frame_0060.png)
- Gate 4 (ROS 2 Jazzy closed-loop frame 120):
  ![Gate 4 Frame 120](assets/bob-arm6-verification/frame_0120.png)
- Preview GIF (177 KB):
  ![Gate 4 Preview GIF](assets/bob-arm6-verification/gate4_closed_loop_preview.gif)
- Full H.264 MP4 (53 KB): [gate4_closed_loop.mp4](assets/bob-arm6-verification/gate4_closed_loop.mp4)

## 5. Sim-to-Real Real-Hardware SysID Calibration Checklist

Before deploying trained policies or motion plans to physical hardware:
1. **Joint Zero-Offset & DH Calibration**: Measure EE pose across `>= 12` laser-tracker / probe targets and fit residual `theta0`, `a`, `d` offsets.
2. **Stribeck Friction & Damping ID**: Run slow constant-velocity sinusoidal sweeps per joint to fit Coulomb (`Fc`), viscous (`b`), and static (`Fs`) friction.
3. **Payload & Inertia Residual Check**: Compare commanded motor current (`tau = K_t * I`) against inverse-dynamics torque predicted from `inertials.json` to detect unmodeled cable harnesses or mounting brackets.
4. **Control Latency Loopback**: Measure round-trip fieldbus + servo delay (ms) and configure `ControlLatencyBuffer` in `sim2real_hooks.py`.
5. **Camera Hand-Eye Calibration**: Run Tsai-Lenz / Park-Martin calibration and inject measured residual uncertainty into `CameraCalibrationPerturber` for visual Domain Randomization.
