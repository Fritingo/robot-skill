# Blender to Isaac Sim USD Reference

## 1. Units, Coordinate System, and Transforms

Isaac Sim 6.0 expects **meters** (`metersPerUnit = 1.0`) and **Z-up** (`upAxis = "Z"`).
In Blender 4.5+:

```python
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 1.0
```

Before exporting USD:
- Ensure each link/mesh has its origin at the intended joint pivot.
- Apply rotation and scale so USD prims do not carry non-unit scale:
  `bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)`.

## 2. Materials & USD Export

Use Principled BSDF materials and export with materials enabled:

```python
bpy.ops.wm.usd_export(
    filepath=out_path,
    export_materials=True,
    selected_objects_only=False,
)
```

## 3. Blender MCP Protocol (`127.0.0.1:9876`)

The `blender-mcp` addon listens on TCP `127.0.0.1:9876` and accepts newline-delimited JSON:

```json
{"type": "get_scene_info", "params": {}}
```

Common `type` values:
- `get_scene_info`
- `get_object_info` (`{"name": "<object_name>"}`)
- `execute_code` (`{"code": "<python_code>"}`)
- `get_viewport_screenshot` (`{"filepath": "<png_path>", "max_size": 800}`)

## 4. Pod Environment & Troubleshooting

- If `127.0.0.1:9876` refuses connection, Blender GUI may not be running or the `blender-mcp`
  addon is not enabled. Use `run-headless` for reproducible CI/batch USD generation.
- Validate exported USD with `../robot-infra-orchestrator/scripts/validate_isaac_ros.py --usd <file>`.
