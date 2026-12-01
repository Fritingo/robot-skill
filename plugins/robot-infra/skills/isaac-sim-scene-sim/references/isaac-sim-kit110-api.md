# Isaac Sim 6.x (Kit 110) API & Standalone Rules

## 1. `SimulationApp` Startup Order

- Instantiate `SimulationApp(...)` **before** importing `omni.*`, `pxr.*`, `carb`, or `isaacsim.core.*`.
- Always pass explicit `"width"` and `"height"` (e.g., `1280`, `720`) in `SimulationApp` config.
- On read-only shared PVCs, pass `"--portable-root", os.environ["ISAAC_KIT_PORTABLE_ROOT"]` in
  `extra_args` when `ISAAC_KIT_PORTABLE_ROOT` is set.
- Disable multi-GPU and telemetry in single-GPU MIG Pods:
  - `--/renderer/multiGpu/enabled=false`
  - `--/renderer/activeGpu=0`
  - `--/exts/omni.kit.telemetry/enabled=false`

## 2. `isaacsim.*` Namespaces Only (No `omni.isaac.*`)

Isaac Sim 6.x (Kit 110) removed/deprecated `omni.isaac.*`. Use `isaacsim.*`:

| Legacy (Do Not Use) | Isaac Sim 6.x (Kit 110) |
|---|---|
| `omni.isaac.kit.SimulationApp` | `from isaacsim import SimulationApp` |
| `omni.isaac.core.utils.extensions` | `from isaacsim.core.experimental.utils import app as app_utils` |
| `omni.isaac.core.utils.nucleus.get_assets_root_path` | `from isaacsim.storage.native import get_assets_root_path` |
| `omni.isaac.core.World` | `from isaacsim.core.api import World` |
| `omni.isaac.ros2_bridge` | `app_utils.enable_extension("isaacsim.ros2.bridge")` |
| `omni.isaac.core_nodes.*` | `isaacsim.core.nodes.*` |

## 3. `SIGALRM` Close Guard

`simulation_app.close()` can deadlock in `carb.tasking` while holding the GIL. Wrap it with a
`SIGALRM` watchdog (120 s) that sends `SIGKILL` to the process if it hangs:

```python
import os, signal

def _watchdog_kill(signum, frame):
    os.kill(os.getpid(), signal.SIGKILL)

def close_app():
    prev = signal.signal(signal.SIGALRM, _watchdog_kill)
    signal.alarm(120)
    try:
        simulation_app.close()
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, prev)
```

## 4. Offline Assets

- Use `get_assets_root_path()` (honors `ISAACSIM_ASSET_ROOT`, e.g. `/opt/isaac-sim-assets`).
- Never hardcode `s3://`, `omniverse://`, `/home/<user>/`, or private IPs.
