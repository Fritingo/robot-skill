# Bob `.pipe` CAD-to-Physics Pipeline Reference

## 1. Core `.pipe` Primitives (Z-up, meters, degrees)

- `cyl(r, h, segs=32)`: cylinder centered at origin (`z0=` places bottom at `z0`).
- `polygon(n, r, h)`: regular n-gon prism (use `n=6` for hex nuts/bolt heads).
- `cone(r0, r1, h)` / `pipe(ro, ri, h)`: tapered shafts, sleeves, washers.
- `revolve([(r, z), ...], segs=32)`: axisymmetric bodies around Z.
- `tube([(x, y, z), ...], r=...)`: cables, pipes, handles.
- `thread(...)`: helical screw threads (prefer coarser `segs` during preview, full resolution for export).
- Ops: `add(b)` (`+`), `cut(b)` (`-`), `intersect(b)` (`*`), `bevel(edge, w, segs=1)`, `fillet(edge, w, segs=4)`, `move(x, y, z)`, `rot(rx, ry, rz)`, `align_z0(z)`, `on(base)`.

## 2. `bob eval --json` Output Checks

`bob eval --json part.pipe` returns per-part geometry metadata:
- `watertight`: boolean — must be `true` for PhysX convex/SDF collision and accurate volume.
- `volume`: float (`m^3`) — used directly for `mass = rho * volume`.
- `bbox`: `[[xmin, ymin, zmin], [xmax, ymax, zmax]]` or `{"min": [...], "max": [...]}` (in meters).
- `components`: integer (omitted when `1`, reported when `!= 1`) — must be `1`.
- `genus`: integer (omitted when `0`, reported when `!= 0`) — e.g. `1` for a through-hole nut.
- `warnings`: list of strings — must be empty (`[]`).

## 3. Material Densities & Inertial Math

Default material densities (`kg/m^3`) in `scripts/bob_physics_gate.py`:
- `steel`: `7850.0`
- `brass`: `8500.0`
- `aluminum`: `2700.0`
- `abs`: `1040.0`

Bounding-box solid approximation for quick URDF/USD sanity checks (`dx, dy, dz` from `bbox`):
- `mass = rho * volume`
- `ixx = mass * (dy^2 + dz^2) / 12`
- `iyy = mass * (dx^2 + dz^2) / 12`
- `izz = mass * (dx^2 + dy^2) / 12`

## 4. GLB/STL -> Blender / USD / URDF -> Isaac Sim PhysX

1. Run `bob eval --json part.pipe` and `bob_physics_gate.py --pipe part.pipe`.
2. Export mesh: `bob --out part.glb part.pipe` (or `.stl` for raw collision geometry).
3. Import into Blender 4.5 (meters, `scale_length = 1.0`), apply transforms, add `COL_Collision` proxy, export USD.
4. Author URDF/USD rigid body with the real `mass` and `ixx/iyy/izz` from `--inertials-out`.
5. In Isaac Sim 6.2 (Kit 110), assign PhysX collision approximation (`convexDecomposition` for nuts/holes, `convexHull` for solid links) and verify contact forces & no tunneling.

## 5. Common Physics Pitfalls

- **Non-watertight CSG**: causes silent zero-mass or bad inertia tensors in PhysX.
- **Convex hull on a nut**: fills in the center hole so bolts cannot thread through — use `convexDecomposition` or SDF mesh collision.
- **Floating gripper / detached links**: never hardcode world poses per link; always compute via `FK(q)`.
- **Thread/pitch mismatch**: verify `|(z - z0) + pitch * (theta / 2pi)| < 1e-3 m` across the full rotation.
