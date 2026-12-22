# Hardware Co-Design & CAE Reference

## 1. Hardware-Last 3-Step Escalation

Never redesign hardware to compensate for an unverified software or controller flaw. Escalate in strict order:

1. **Software & Control First** — tune planner, gains, trajectory smoothing, grasp pose, and perception before touching CAD.
2. **Low-Cost Fixture / Tooling Change** — add passive guides, chamfered lead-ins, or printed adapters that preserve the base robot.
3. **Actuator / Structural Hardware Change** — only after `codesign_eval_gate.py autopsy` classifies persistent failures as `hardware_gap` (torque saturation, base slip, peak wrench violation, or safety veto).

## 2. Fail-Early Cost Ladder

Catch defects at the cheapest stage:

| Stage | Gate Tool | Cost |
| --- | --- | --- |
| **Gate 0 — Electrical & BOM** | `codesign_eval_gate.py validate-manifest` | Seconds (JSON) |
| **Gate 1 — CAD & Printability** | `printable_cad_gate.py` / `gate1_cad.py` | Seconds (STL) |
| **Gate 2 — Kinematics & Inertia** | `gate2_kinematics_inertia.py` | Seconds (URDF) |
| **Gate 3 — Physics Sim (PhysX TGS)** | `gate3_isaac_physics.py` | Minutes (headless) |
| **Gate 4 — Closed-Loop & CRN Eval** | `codesign_eval_gate.py compare` | Minutes (paired seeds) |
| **Physical Prototype** | Real-hardware SysID | Hours + filament/BOM |

## 3. IKEA-Simple Printer-Agnostic CAD Rules

- Default build volume: `220 x 220 x 220 mm` (allow 90° XY rotation).
- Minimum bed adhesion contact area at `z_min`: `>= 25 mm²` (`>= 50 mm²` with `--strict-codesign`).
- Unsupported overhangs above `z_min` (`n_z < -sin(45°)`): `<= 5.0%` of surface area (`<= 3.5%` with `--strict-codesign`).
- Keep `<= 2` structural screw sizes per assembly (`structural_screw_sizes <= 2` in Gate 0 manifest).
- Provide cavity clearance probes (`--verify-cavity-probe-mm=x,y,z,r`) for fastener heads, cables, and moving linkages.
- Flag high-concavity meshes (`concavity_ratio > 0.10`) for convex decomposition before physics import.

## 4. Structural FEA / CAE (`STRICT_REAL_SOLVE`) Routing

When load-bearing brackets, wrists, or base plates approach material yield or buckling limits:

- Do **not** substitute heuristic guesses or analytic beam formulas as final sign-off.
- Route structural checks to a real FEA/CAE solver (`STRICT_REAL_SOLVE`) with pinned material properties (`E`, `nu`, `rho`, `sigma_y`), explicit boundary conditions, and mesh convergence verification.
- Record solver version, peak von Mises stress, safety factor, and max deflection alongside the `ManipulationAssetBundle` (`bundle.json`).
