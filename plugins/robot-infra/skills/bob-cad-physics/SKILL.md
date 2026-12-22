---
name: bob-cad-physics
description: >-
  Parametric CAD-to-physics QA loop using Bob (.pipe v1.0.3): watertight/manifold/genus checks,
  exact bbox contact, real density-based inertial calculation (mass = rho * volume), anti-floating-part
  FK(q) kinematics verification, GLB/STL to Blender/USD/URDF to Isaac Sim PhysX, and air-gap pinned
  SHA256 installation.
---

# Bob CAD-to-Physics Skill (`bob v1.0.3`)

Use this skill when building parametric mechanical parts (bolts, nuts, brackets, gears, housings, tools) with **Bob** (`.pipe`) for robotics simulation in Blender 4.5, URDF, and Isaac Sim 6.2 (PhysX).

## 1. Air-Gap Pinned Installation

Install the prebuilt Linux binary with exact SHA256 verification (never run unverified `curl | sh`):

```bash
mkdir -p ~/.local/bin
curl -fsSL -o ~/.local/bin/bob \
  https://github.com/Bndrwe/bob/releases/download/v1.0.3/bob-linux-x86_64
echo "ebcb7e79f46af209b80297e2a1a88e5ee8f0501f206c194c0f1b3a894f70bc2a  $HOME/.local/bin/bob" | sha256sum -c -
chmod 0755 ~/.local/bin/bob
bob spec | head -n 20
```

## 2. Physical CAD QA Loop (`bob eval --json`)

Every `.pipe` asset MUST pass `bob eval --json` **before** exporting GLB/STL to Blender/USD/URDF:

- `watertight == true` (no open shells or inverted normals)
- `warnings == []` (zero geometry/CSG warnings)
- `components == 1` (no accidental floating fragments)
- Expected `genus` (e.g., `0` for solid bolt/link, `1` for hex nut/washer/ring)
- Exact vertical `bbox` contact (`|top.bbox.min[2] - support.bbox.max[2]| <= tol`)
- Real material mass & inertia: `mass = rho * volume` (`steel`, `brass`, `aluminum`, `abs`)

Run the automated gate:

```bash
python3 scripts/bob_physics_gate.py \
  --pipe examples/bolt_nut_pair.pipe \
  --material brass \
  --require-parts bolt,nut \
  --expect-genus nut=1 \
  --contact nut:bolt:0.001 \
  --inertials-out /tmp/bolt_nut_inertials.json
```

Use `--dry-run` to validate CLI arguments and print the planned `bob eval --json` command without invoking `bob`.

## 3. Anti-Floating-Part Rule & Kinematics Gate

Never animate robot links with independent global coordinates that drift from parent joints:

- Define every robot link in its **local joint frame**, driven strictly by parent-child forward kinematics `FK(q)`.
- Model parallel grippers as a **wrist body + 2 independently actuated prismatic fingers** (never fused static U-blocks), with inner contact faces at `y = 0.0` so `±(gap/2)` closes flush on workpiece flats.
- Verify every timestep `t` in your trajectory JSON with `--check-kinematics`:
  - Link detachment `< 1e-4 m` (`0.000m` gap)
  - Nut-to-socket seating `< 1e-3 m` while grasped
  - Actuated clamp: `clamp_jaw_gap_error_m <= 5e-4`, `clamp_center_error_m <= 1e-3`, `clamp_axis_alignment_deg <= 1.0°`
  - Inter-arm tool clearance `>= 3e-3 m` (`3 mm`)
  - Fixture grounding `workpiece_support_gap_m <= 5e-4`
  - Servo limits: `max_joint_vel_rad_s <= 3.14`, `max_joint_acc_rad_s2 <= 12.0`
  - Helical pitch law `|(z - z0) + pitch * (theta / 2pi)| < 1e-3 m`
  - Coaxial error `< 1e-3 m` & ground clearance `min_z >= 0.0`
- Verify production PhysX/actuator/DR config with `--check-sim2real`:

```bash
python3 scripts/bob_physics_gate.py --check-kinematics trajectory_check.json
python3 scripts/bob_physics_gate.py --check-sim2real sim2real_physics_spec.json
```

## 4. Pipeline & References

- See [references/sim-to-real-production-checklist.md](references/sim-to-real-production-checklist.md) for the mandatory production sim-to-real 1-shot checklist (`--require-parts`, actuated fingers, TGS PhysX, multi-angle QA).
- See [references/bob-physics-pipeline.md](references/bob-physics-pipeline.md) for `.pipe` primitives (`thread`, `bevel`, `cut`, `add`, `revolve`, `tube`), JSON schema, inertial math, GLB/STL -> Blender/USD/URDF -> Isaac Sim PhysX workflow, and common pitfalls.
- See [examples/bolt_nut_pair.pipe](examples/bolt_nut_pair.pipe) for a verified parametric M24 bolt + brass hex nut (`genus=1`).
