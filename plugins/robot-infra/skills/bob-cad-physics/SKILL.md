---
name: bob-cad-physics
description: >-
  Parametric CAD-to-physics QA loop using Bob (.pipe v1.0.3): watertight/manifold/genus checks,
  exact bbox contact, real density-based inertial calculation (mass = rho * volume), anti-floating-part
  FK(q) kinematics verification, GLB/STL to Blender/USD/URDF to Isaac Sim PhysX, and air-gap pinned
  SHA256 installation.
---

# Bob CAD-to-Physics Skill (`bob v1.0.3` / One-Shot Pipeline v3.7.0)

Build production-grade, minimal Sim-to-Real Gap robotics models from scratch using **Bob (`.pipe`) -> Blender 4.5 -> REP-103 URDF/SRDF -> Isaac Sim 6.2 PhysX TGS -> ROS 2 Jazzy**, verified end-to-end by 4 deterministic gates.

## 1. Air-Gap Pinned Installation

```bash
mkdir -p ~/.local/bin
curl -fsSL -o ~/.local/bin/bob \
  https://github.com/Bndrwe/bob/releases/download/v1.0.3/bob-linux-x86_64
echo "ebcb7e79f46af209b80297e2a1a88e5ee8f0501f206c194c0f1b3a894f70bc2a  $HOME/.local/bin/bob" | sha256sum -c -
chmod 0755 ~/.local/bin/bob
```

## 2. One-Shot End-to-End Pipeline (Gates 1-4)

Run the full unattended pipeline from a single centralized `robot_spec.yaml` + SI-unit `.pipe` directory:

```bash
export ISAAC_KIT_PORTABLE_ROOT="${ISAAC_KIT_PORTABLE_ROOT:-$HOME/.isaac-sim-6.2/kit}"
python3 scripts/run_one_shot_pipeline.py \
  --spec examples/bob_arm6_spec.yaml \
  --pipes-dir examples/bob_arm6_pipes \
  --out-dir ~/bob_arm6_bench/build \
  --clean
```

| Stage | Script | Hard Gate Criteria |
| --- | --- | --- |
| **Gate 1 — CAD & Watertight** | `scripts/gate1_cad.py` + `scripts/mesh_inertia.py` | `watertight==true`, `non_manifold==0`, `boundary_edges==0`, `shell_count==1`, zero warnings, bbox err `<= 0.5 mm`, exact 3x3 inertia positive-definite + triangle inequalities |
| **Visual/Collision Prep** | `scripts/blender_bob_to_usd.py` | Headless Blender 4.5 glTF Y-up -> Z-up bbox check (`<= 0.5 mm`), Smart UV, Cycles PBR bake (`BaseColor`/`Metallic`/`Roughness`/`Normal`), Z-up OBJ+USD visual, convex hull collision STL |
| **URDF & MoveIt 2 Config** | `scripts/build_urdf_from_spec.py` | REP-103 joint-local frames, exact `<inertial>` (full 3x3), real `<limit>`/`<dynamics>`, minimal adjacent-only SRDF `disable_collisions` |
| **Gate 2 — Kinematics & Inertia** | `scripts/gate2_kinematics_inertia.py` | `check_urdf` exit 0, no placeholder inertia, Home 3D capsule clearance `>= 3 mm`, URDF FK vs analytic DH `pos_err < 0.5 mm` & `ori_err < 0.05 deg` |
| **Gate 3 — Isaac Sim 6.2 PhysX** | `/opt/isaac-sim/python.sh scripts/gate3_isaac_physics.py` | `TGS` (`dt=1/240s`, CCD, `pos_iter=24`), 5s gravity-hold droop `< 0.5 deg`, jitter `< 0.05 deg`, block contact penetration `< 3 mm`, RTX screenshot |
| **Gate 4 — ROS 2 Closed-Loop** | `scripts/gate4_isaac_ros2_sim.py` + `scripts/gate4_ros2_moveit.py` | FastDDS `127.0.0.1` UDPv4-only, 4/4 targets converged (`< 0.05 rad`), Joint RMSE `< 0.05 rad`, effort saturation `< 0.90`, MP4 + GIF capture |

## 3. Standalone CAD, Printability & Co-Design Gates

```bash
python3 scripts/bob_physics_gate.py \
  --pipe examples/bolt_nut_pair.pipe --material brass \
  --require-parts bolt,nut --expect-genus nut=1 --contact nut:bolt:0.001 \
  --inertials-out /tmp/bolt_nut_inertials.json
python3 scripts/bob_physics_gate.py --check-kinematics trajectory_check.json
python3 scripts/bob_physics_gate.py --check-sim2real sim2real_physics_spec.json

# FDM printability, watertight manifold, cavity probe & ManipulationAssetBundle v1.0
python3 scripts/printable_cad_gate.py part.stl --bed-mm 220,220,220 --strict-codesign \
  --verify-cavity-probe-mm=0,-10,5,2.5 --emit-bundle bundle.json --asset-name wrist_bracket --mass-kg 0.12
python3 scripts/printable_cad_gate.py --validate-bundle bundle.json

# Hardware co-design Gate 0 manifest, eval report, autopsy & paired CRN compare
python3 scripts/codesign_eval_gate.py validate-manifest parts_manifest.json
python3 scripts/codesign_eval_gate.py validate report.json
python3 scripts/codesign_eval_gate.py autopsy report.json --max-wrench-n 15 --max-base-slip-mm 1.0
python3 scripts/codesign_eval_gate.py compare --baseline a.json --candidate b.json --max-wrench-n 15 --max-base-slip-mm 1.0
```

## 4. Production Anti-Patterns (Learned From Iterations 1-2)

- **Bob custom material names**: Use built-in presets (`steel`, `aluminum`, `brass`, `abs`) inside `.pipe` to avoid `bob eval` warnings; set exact engineering densities (`al6061=2700`, `ss304=7930`, `cfrp=1600`) in `robot_spec.yaml`.
- **Blender bundled Python**: Never `import yaml` inside Blender `--python` scripts; pass JSON (`gate1_report.json`) instead.
- **Blender OBJ axis default**: Always pass `forward_axis="Y", up_axis="Z"` to `bpy.ops.wm.obj_export()` — default Y-up silently rotates URDF visuals 90 degrees!
- **Isaac Sim 6.2 launcher**: Never call `SimulationApp(...)` inside `launch-isaac-sim --python` (causes nested Kit hang); use `/opt/isaac-sim/python.sh` for standalone scripts.
- **Air-Gap ground plane**: Never call `world.scene.add_default_ground_plane()` offline (triggers 20s S3 timeout); define a local `Cube` with `UsdPhysics.CollisionAPI`.
- **Isaac Sim 6.2 URDF API**: Use `URDFImporter` + `URDFImporterConfig` (`isaacsim.asset.importer.urdf`) instead of removed legacy `URDFCreateImportConfig`/`URDFParseAndImportFile` commands.
- **Fast acceleration torque spikes**: Use smoothstep/minimum-jerk ramps (`>= 80` steps) in closed-loop tests so transient torque stays below `0.90` of `effort` limit.
- **USD nested `strongerThanDescendants` overrides**: Bind calibrated `UsdPreviewSurface` materials directly on `UsdGeom.Mesh` and `UsdGeom.Subset` prims (via `isaac_scene_common.apply_link_pbr_materials`) — binding on parent Xforms washes out imported link colors.
- **SSOT collision-scene parity**: Drive physical workstation pedestals in both Isaac Sim and MoveIt 2 `/collision_object` from `gate4_station_indices` in `robot_spec.yaml` (`resolve_station_indices`), skipping high transit waypoints.

## 5. References

- [references/hardware-codesign-and-cae.md](references/hardware-codesign-and-cae.md) — Hardware-Last escalation, Fail-Early cost ladder, printer-agnostic CAD rules, and FEA/CAE routing.
- [references/sim-to-real-production-checklist.md](references/sim-to-real-production-checklist.md) — Production Sim-to-Real & Real-Hardware SysID checklist.
- [references/bob-physics-pipeline.md](references/bob-physics-pipeline.md) — `.pipe` primitives, inertial math, and troubleshooting.
- [examples/bob_arm6_spec.yaml](examples/bob_arm6_spec.yaml) — Reference 6-DOF arm spec with DH table & 12 FK configs.
- `scripts/sim2real_hooks.py` — Reusable latency buffer, encoder noise, camera calibration, and DR hooks.
