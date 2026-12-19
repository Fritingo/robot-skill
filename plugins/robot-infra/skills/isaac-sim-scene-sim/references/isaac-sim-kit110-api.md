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

## 4. Offline Assets & Multi-Tenant Air-Gap Environment

- **Shared RO Assets**: Mount `isaac-assets-rox` at `/opt/isaac-assets` (`ISAACSIM_ASSET_ROOT`, legacy fallback `/opt/isaac-sim-assets`);
  use `get_assets_root_path()`. Never hardcode `s3://`, `omniverse://`, `/home/<user>/`, or private IPs.
- **Selkies `LD_PRELOAD` Interposers**: Keep `SELKIES_ENABLE_INTERPOSERS=false` (Pod default) so
  `selkies_input_interposer.so` does not intercept `__xstat` and cause `libnvidia-ngx` SIGSEGV during
  Vulkan RTX initialization (`launch-isaac-sim` also strips interposers defensively).
- **ROS 2 Bridge (`ISAAC_ENABLE_ROS2_BRIDGE=1`)**: `launch-isaac-sim` strips `/opt/ros/*` from
  `LD_LIBRARY_PATH` and `AMENT_PREFIX_PATH` to prevent Jazzy ABI clashes, while preserving
  `FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Isaac Sim 6.2 (Kit 110) URDFImporter & PhysX VariantSet
- Use `from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig` (not legacy `URDFCreateImportConfig`).
- `URDFImporter` outputs a layered USD with `variantSet "Physics"` unselected by default:
  ```python
  arm_prim = stage.GetPrimAtPath("/custom_arm")
  if arm_prim.IsValid() and arm_prim.GetVariantSets().HasVariantSet("Physics"):
      arm_prim.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
  ```
- Apply `UsdPhysics.DriveAPI.Apply(jprim, "angular")` (`stiffness`, `damping`, `maxForce`) on each revolute joint under `/<robot>/Physics/<joint>`.
- Read target spheres and obstacles from a shared SSOT YAML (`spec/scenario_targets.yaml`) rather than duplicating coordinates.
