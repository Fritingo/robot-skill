---
name: blender-mcp-usd
description: >-
  Author and export robot/scene USD assets from Blender 4.5+ for Isaac Sim 6.0 using
  blender-mcp (TCP 127.0.0.1:9876) or headless `blender --background --python`: scene setup
  (meters, Z-up), transform apply, PBR materials, USD export, and MCP client/Pod config.
  中文觸發: Blender MCP、Blender 匯出 USD、9876、Blender 建機器人模型、USD 材質匯出.
  Not for live Isaac Sim scene authoring (use isaac-sim-usd-authoring) or ROS 2 graph ops.
---

# Blender MCP & USD Export

Author robot and environment assets in Blender 4.5+ and export clean USD for Isaac Sim 6.0.
Details: [blender-to-isaac-usd.md](references/blender-to-isaac-usd.md),
[robot-infra-v6-env.md](../robot-infra-orchestrator/references/robot-infra-v6-env.md),
[troubleshooting-qa.md](../robot-infra-troubleshooting/references/troubleshooting-qa.md).

## Hard constraints

1. **Loopback-only MCP**: `blender-mcp` listens on `127.0.0.1:9876` (`{"type": ..., "params": ...}` JSON).
   Never bind or expose it to `0.0.0.0` without explicit operator authorization (`--allow-non-loopback`).
2. **Processes belong to the user**: do not start, restart, or kill Blender GUI or `blender-mcp-launch`
   unless requested. Use `blender_mcp_client.py` to probe or run headless `--background --python`.
3. **Units & Axes**: always set `scene.unit_settings.system = 'METRIC'`, `scale_length = 1.0`,
   Z-up, and apply transforms (`bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)`)
   before USD export.
4. **Zero hardcoded user paths**: never hardcode `/home/<user>/` in scripts or examples; use CLI flags
   or environment variables (`BLENDER_USD_OUT`, `BLENDER_BIN`).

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
