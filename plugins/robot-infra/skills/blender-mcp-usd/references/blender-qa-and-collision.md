# Blender Robotics QA & Collision Proxy Reference

Robotics adaptation of `collision-proxy`, `qa-review`, `validation-checklist`, and `export-pipeline` for Isaac Sim 6.x USD assets.

## 1. Collection & Collision Proxy Architecture

Separate visual geometry from physics colliders using dedicated collections:
- `COL_Visual`: render meshes (`base_link`, `link_1`, `link_2`, etc.) with `Principled BSDF` materials.
- `COL_Collision`: simplified convex hulls or primitives (`<link>_col`, e.g., `base_link_col`, `link_1_col`).

### Collision Proxy Rules
1. **Prefer primitives & convex hulls**: use boxes, capsules, spheres, or simplified convex hulls over high-poly render meshes.
2. **Watertight & convex**: no holes, no non-manifold edges, no internal faces.
3. **Applied scale**: `scale == (1.0, 1.0, 1.0)` via `bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)`.
4. **Aligned origins**: each `COL_Collision` proxy origin must match its corresponding `COL_Visual` link pivot.
5. **No render materials**: keep collision proxies lightweight (no textures/shaders needed).

## 2. Pre-Export Validation Checklist

Run `python3 scripts/blender_mcp_client.py scene-audit` (live or `--headless --blend <file>`) and verify:

### Scale & Transform
- [ ] `scene.unit_settings.system == 'METRIC'` and `scale_length == 1.0` (1 unit = 1 meter)
- [ ] Z-up orientation; link origins at intended joint pivots
- [ ] All mesh objects have applied scale `(1, 1, 1)`

### Topology & Geometry
- [ ] No loose vertices, edges, or faces
- [ ] No inverted normals or non-manifold/internal faces
- [ ] Clean quad/tri topology without excessive polycount

### Organization & Materials
- [ ] `COL_Visual` and `COL_Collision` collections present and populated
- [ ] Every mesh in `COL_Visual` has at least one `Principled BSDF` material slot (no unused empty slots)
- [ ] No external texture/asset downloads (air-gap compliant)

## 3. Screenshot QA Review

Capture key angles using `viewport-screenshot` (or headless render) before final USD export:
1. **3/4 hero angle** — overall silhouette, proportions, and link hierarchy
2. **Ortho profile (front/side/top)** — joint pivot alignment and ground contact
3. **Wireframe / collision overlay** — verify `COL_Collision` proxies tightly bound `COL_Visual`
4. **Material / lookdev** — verify `Principled BSDF` readability (not blown out or pitch black)

### Defect Severity

| Level | Meaning |
|---|---|
| **Blocker** | Wrong scale, unapplied scale, broken normals, missing `COL_Collision`, air-gap violation |
| **Major** | Misaligned joint pivots, silhouette/readability issues, non-convex collision proxy |
| **Minor** | Naming inconsistencies, unused material slots, minor gaps |
| **Note** | Optional polish |

### Verdict Template

```markdown
## QA Verdict: [Asset Name]

**Result:** SHIP / SHIP WITH NOTES / NO-SHIP
**Scale & Units:** [METRIC 1.0, Z-up, applied scale verified]
**Screenshots:** [3/4 hero, ortho profile, collision overlay]
**Blockers:** [none | list]
**Majors:** [none | list]
**Minors:** [none | list]
**Next actions:** [export USD / fix blockers and re-verify]
```

## v3.1.0 Production Continuity & Framing Gates
- **Zero-Gap Mechanical Joints**: Every revolute joint must span `z=0` with overlapping clevis forks / rotary drums (`detached_links == []` in `blender_mcp_client.py scene-audit`, max AABB gap `<= 0.005 m`).
- **Auto-Framing Camera Formula**: Compute `scene_bbox_radius` from `COL_Visual` world AABBs and place camera at `distance = (radius / sin(fov_v / 2)) * 1.25` (35 mm lens) so base-to-tip fits with ~15% margin.
- **Mandatory Visual Inspection**: Inspect every QA render (`02a` hero, `02b` closeup, `02c` collision) with `read_file` before declaring `SHIP`.
