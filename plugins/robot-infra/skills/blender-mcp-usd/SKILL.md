---
name: blender-mcp-usd
description: >-
  Author, audit, QA-review, and export robot/scene USD assets from Blender 4.5+
  for Isaac Sim 6.x using blender-mcp (blender_mcp.pth, TCP 127.0.0.1:9876) or
  headless `blender --background --python`: Director Brief, COL_Visual/COL_Collision,
  validation checklist, screenshot QA review (SHIP/NO-SHIP), and USD export.
  中文觸發: Blender MCP、Blender 匯出 USD、9876、Blender 建機器人模型、USD 材質匯出.
  Not for live Isaac Sim scene authoring (use isaac-sim-usd-authoring) or ROS 2 graph ops.
---

# Blender MCP & USD Export

Author robot and environment assets in Blender 4.5+ and export clean USD for Isaac Sim 6.x.
References:
- [blender-to-isaac-usd.md](references/blender-to-isaac-usd.md) — `blender_mcp.pth`, air-gap rules, OpenUSD vs URDF+STL/DAE matrix
- [blender-qa-and-collision.md](references/blender-qa-and-collision.md) — `COL_Visual`/`COL_Collision`, validation checklist, screenshot QA (`SHIP` / `SHIP WITH NOTES` / `NO-SHIP`)
- [robot-infra-v6-env.md](../robot-infra-orchestrator/references/robot-infra-v6-env.md)
- [troubleshooting-qa.md](../robot-infra-troubleshooting/references/troubleshooting-qa.md)

## Hard constraints

1. **Loopback-only MCP**: `blender-mcp` (`blender_mcp.pth` / `blender-mcp-launch`) listens on `127.0.0.1:9876` (`{"type": ..., "params": ...}` JSON). Never bind or expose to `0.0.0.0` without explicit authorization (`--allow-non-loopback`).
2. **Processes belong to the user**: do not start, restart, or kill Blender GUI or `blender-mcp-launch` unless requested. Use `blender_mcp_client.py` to probe or run headless `--background --python`.
3. **Air-gap**: never download external assets from PolyHaven, Sketchfab, or Hyper3D. Build procedural/mesh geometry and `Principled BSDF` (`UsdPreviewSurface`) materials locally.
4. **Units & Axes**: `scene.unit_settings.system = 'METRIC'`, `scale_length = 1.0`, Z-up, and `bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)` before USD export.
5. **Zero hardcoded user paths**: never hardcode `/home/<user>/` in scripts or examples; use CLI flags or env vars (`BLENDER_USD_OUT`, `BLENDER_BIN`).

## Workflow: Director Brief -> Build -> Audit -> QA -> USD Export

1. **Director Brief**: define link hierarchy, dimensions (meters), joint pivots, `COL_Visual` vs `COL_Collision` collections, and target export format (`.usd` / `.usda` / `.usdc`).
2. **Build**: author `COL_Visual` meshes + simplified convex/primitive proxies in `COL_Collision` with aligned origins and `Principled BSDF` materials.
3. **Scene Audit & Validation Checklist**: run `scene-audit` (checks non-unit scale, inverted/loose geometry, missing `COL_Collision`, material slots) and verify [blender-qa-and-collision.md](references/blender-qa-and-collision.md).
4. **Screenshot QA Review**: capture key angles via `viewport-screenshot` (or headless render) and issue an explicit `SHIP` / `SHIP WITH NOTES` / `NO-SHIP` verdict.
5. **USD Export & Verify**: export via `wm.usd_export(..., export_materials=True)` and validate with `validate_isaac_ros.py`.

## Session start

```bash
python3 ../robot-infra-orchestrator/scripts/env_preflight.py --pretty
python3 scripts/blender_mcp_client.py health
python3 scripts/blender_mcp_client.py scene-info
```

## MCP Client (`scripts/blender_mcp_client.py`)

Stdlib-only Python 3.10+ client speaking the `127.0.0.1:9876` JSON protocol (`--dry-run` supported):

| Subcommand | Purpose |
|---|---|
| `health` | Check TCP connectivity to `127.0.0.1:9876` and Blender MCP addon |
| `scene-info` | Query active scene objects, units, and collections |
| `object-info --name <obj>` | Inspect object transforms, dimensions, and materials |
| `exec --code "..."` / `--file <py>` | Execute Python in the live Blender session |
| `scene-audit [--headless --blend <f>]` | Audit non-unit scales, inverted/loose geometry, `COL_Collision`, material slots |
| `export-usd --out <path.usd>` | Trigger USD export from the live scene |
| `viewport-screenshot --out <png>` | Capture viewport screenshot |
| `run-headless --script <py>` | Run `blender --background [--blend <f>] --python <py>` with timeout |

## Headless 2-DOF Arm Example

```bash
python3 scripts/blender_mcp_client.py run-headless \
    --script examples/build_2dof_arm_usd.py --timeout 60
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --usd /tmp/two_dof_arm.usd
```

See [examples/mcp_config.pod.json](examples/mcp_config.pod.json) for Pod MCP client wiring.
