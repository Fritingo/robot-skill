# Blender to Isaac Sim USD Reference

## 1. Units, Coordinate System, and Transforms

Isaac Sim 6.x expects **meters** (`metersPerUnit = 1.0`) and **Z-up** (`upAxis = "Z"`).
In Blender 4.5 LTS:

```python
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 1.0
```

Before exporting USD:
- Ensure each link/mesh has its origin at the intended joint pivot.
- Apply rotation and scale so USD prims do not carry non-unit scale:
  `bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)`.

## 2. Air-Gap Rules (No External Downloads)

In air-gapped `robot-infra` Pods, external asset/model/texture downloads are **strictly forbidden**:
- **Never** call PolyHaven, Sketchfab, or Hyper3D MCP tools or download remote textures/HDRIs/meshes.
- Author all geometry locally using Blender mesh primitives, procedural modifiers, or local CAD imports.
- Author all materials locally using `Principled BSDF` nodes (which Blender's USD exporter maps to `UsdPreviewSurface`).

## 3. Materials & OpenUSD vs URDF+STL/DAE Matrix

Export USD with `Principled BSDF` -> `UsdPreviewSurface`:

```python
bpy.ops.wm.usd_export(
    filepath=out_path,
    export_materials=True,
    selected_objects_only=False,
)
```

| Aspect | OpenUSD (`.usd` / `.usda` / `.usdc`) | URDF + STL / DAE |
|---|---|---|
| **Isaac Sim 6.x Support** | Native first-class scene & physics format | Imported & converted via URDF Importer |
| **Materials** | `Principled BSDF` -> `UsdPreviewSurface` | STL: none; DAE: basic Phong/Lambert |
| **Units & Axes** | `metersPerUnit = 1.0`, `upAxis = "Z"` | Meters, Z-up (ROS REP-103) |
| **Hierarchy & Pivots** | Preserves parent/child & collection structure | Separate `<link>` + `<joint>` XML |
| **Collision Proxies** | `COL_Collision` prims with PhysicsCollisionAPI | `<collision>` tags pointing to convex STL |
| **Verification** | `validate_isaac_ros.py --usd <file>` | `check_urdf` + Isaac Sim URDF import |

## 4. Blender MCP Protocol (`blender_mcp.pth`, `127.0.0.1:9876`)

In `robot-infra` Pods, Blender 4.5 LTS ships with `blender_mcp.pth` pre-installed and `blender-mcp-launch`
available to start Blender with the MCP addon listening on TCP `127.0.0.1:9876` (newline-delimited JSON):

```json
{"type": "get_scene_info", "params": {}}
```

Common `type` values:
- `get_scene_info`
- `get_object_info` (`{"name": "<object_name>"}`)
- `execute_code` (`{"code": "<python_code>"}`)
- `get_viewport_screenshot` (`{"filepath": "<png_path>", "max_size": 800}`)

## 5. Pod Environment & Troubleshooting

- If `127.0.0.1:9876` refuses connection, Blender GUI may not be running or `blender-mcp-launch` has not been started by the user. Use `run-headless` (`blender --background --python`) for reproducible CI/batch USD generation.
- Validate exported USD with `../robot-infra-orchestrator/scripts/validate_isaac_ros.py --usd <file>`.
