# Isaac Sim 6.x (Kit 110) authoring reference

Targets Isaac Sim 6.2/6.3 as shipped in robot-infra. Official docs and the upstream skills in
`isaac-sim/IsaacSim` `release/6.3/skills` win over this file for edge cases.

## Namespace migration

| Legacy (do not emit) | Current |
|---|---|
| `omni.isaac.core`, `omni.isaac.*` | `isaacsim.*` (`isaacsim.core.experimental.utils.stage`, `.app`, `isaacsim.core.simulation_manager`) |
| `omni.isaac.ros2_bridge.ROS2*` | `isaacsim.ros2.bridge.ROS2*` |
| `omni.isaac.lab` | `isaaclab.*` (`AppLauncher` first) |
| `isaacsim.core.api.World`, `isaacsim.core.utils.stage` | deprecated on Kit 110; use experimental utils and `SimulationManager.setup_simulation(dt=..., device=...)` |

## SimulationApp rules

- Instantiate `SimulationApp` first. Any `isaacsim.*` or `omni.*` import before it fails or
  misbehaves.
- Pass explicit `width` and `height`; omission causes swapchain size mismatches.
- On high-core hosts set `"limit_cpu_threads": 16` (or the CPU quota) to avoid startup stalls.
- On robot-infra add the read-only-PVC `extra_args` from `robot-infra-env.md`.
- Wrap `simulation_app.close()` with a `SIGALRM` watchdog. `close()` can deadlock inside
  `carb.tasking` while holding the GIL, so a Python thread timer never fires:

```python
import os, signal

def _kill(signum, frame):
    os.kill(os.getpid(), signal.SIGKILL)

previous = signal.signal(signal.SIGALRM, _kill)
signal.alarm(120)
try:
    simulation_app.close()
finally:
    signal.alarm(0)
    signal.signal(signal.SIGALRM, previous)
```

## Assets (air-gapped)

```python
from isaacsim.storage.native import get_assets_root_path, path_join
root = get_assets_root_path()
usd = path_join(root, "Isaac/Robots/<asset>.usd")
```

Precedence: `ISAACSIM_ASSET_ROOT` > `ISAACSIM_ASSET_REGION_PROFILE` > CLI setting > experience file >
extension default. `launch-isaac-sim` exports `ISAACSIM_ASSET_ROOT=/opt/isaac-sim-assets` when the pack is
mounted. The pack root used must contain both `Isaac` and `NVIDIA`. Do not derive object URLs or bucket
endpoints. Use `--/omni/client/enabled=false` for purely local work, and
`carb.settings.get_settings().set("/omni/client/timeout_seconds", 10.0)` otherwise. Never bake a
resolved `s3://` path into delivered output.

## Live iteration (python_server)

```bash
launch-isaac-sim --headless --enable isaacsim.code_editor.python_server
```

Wait for `app ready`; server is `127.0.0.1:8226`, loopback only, trust boundary equals this user.
Never expose or forward that port. After opening a stage call update for about 120 steps before
rendering. If the server hangs after a crashed snippet, restart Isaac Sim. Use
`isaac_remote_client.py health` before every session.

## Robot import

- URDF/MJCF via `isaacsim.asset.importer.urdf` / `.mjcf`; Isaac Lab path uses `convert_urdf.py` with
  a `config.yaml`. Use `make_instanceable: true` for RL robots; choose `fix_base` by robot type.
- XACRO is not parsed by the importer. Preferred: `isaacsim.ros2.urdf` reads `robot_description` from
  a running `robot_state_publisher` (File > Import from ROS2 URDF Node); it needs the robot workspace
  sourced before launch so `package://` URLs resolve. Fallback: `xacro robot.xacro > robot.urdf` in a
  sourced workspace, then import.
- Import yields `IsaacRobotAPI`, `IsaacLinkAPI`, `IsaacJointAPI`. Keep USD layered
  (root + physics + appearance). An existing PhysX-only USD converts through the PhysX-to-Newton route,
  not the URDF importer.

## Physics

```python
from pxr import UsdPhysics, PhysxSchema
scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr().Set((0, 0, -1))
scene.CreateGravityMagnitudeAttr().Set(9.81)
px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
px.CreateEnableCCDAttr().Set(True)
px.CreateEnableStabilizationAttr().Set(True)
px.CreateSolverTypeAttr().Set("TGS")
px.CreateTimeStepsPerSecondAttr().Set(60)
```

- Create `PhysicsScene` before play; missing scene is the top cause of first-play hangs.
- Static environment prims get `CollisionAPI` only; dynamic ones `RigidBodyAPI` + `CollisionAPI`.
  Apply translate before scale on scaled static colliders. Strip physics from environment assets
  offline; runtime stripping can crash large stages.
- `GpuMaxNumPartitions=8` for 10+ robots. Articulation oddities: `TGS`, position iterations >= 6,
  instanceable meshes.
- Read poses from physics (`RigidPrim`/`Articulation` APIs), not `XformCache`, while simulating.
- Newton vs PhysX: pick one backend per run; never import `torch` before `timeline.play()` / physics
  settle. Hold-pose check: robot stays put under gravity for 200 frames, velocities finite.

## Sensors and Replicator

- RTX camera/LiDAR/radar need a render product and annotators; physics IMU/contact need the timeline
  playing before `get_data()`. Mount sensors on Xforms under robot links
  (`<robot>/<link>/sensor_mount`).
- Attach annotators before `rep.orchestrator.run()`; the timeline must be playing; call an app update
  once before capture. Isolate each randomization with `rep.new_layer()`.
- Domain randomization: sample from stored nominal values each reset (`*=` on the live model drifts);
  friction `scale` on a zero default does nothing, use `abs`.
- Handoff check: at least one frame of non-zero data (depth > 0, point cloud non-empty, IMU gravity).

## Rendering and capture

- Lights: `DomeLight` (intensity 150-5000 depending on exposure) plus `DistantLight` (>= 500).
  No lights means a black frame, especially headless.
- Iterate with `RayTracedLighting`; `PathTracing` only for final shots. ACES tonemap
  `/rtx/post/tonemap/op=4`. Keep physics at 1/60 and capture every Nth step.
- Delivery gate: PNG at least 150 KB, mean RGB above 30, not flat. Inspect start, middle and end of any
  video; reject warm-up frames. Use `validate_isaac_ros.py --image`.
- Set `DISPLAY` for headless viewport init on Kit 110 when complex scenes fail without it.

## MIG scale limits (approximate, linear in VRAM)

| Metric | 24 GB (1g) | 48 GB (2g) | 96 GB |
|---|---|---|---|
| Total prims | ~25K | ~50K | ~100K |
| Robots / articulations | <= 5 | <= 10 | <= 20 |
| Render resolution | 1600x900 | 1920x1080 | 2560x1440 |

Stay under 90 % VRAM (`nvidia-smi`). Mitigate with instanceable assets, `PointInstancer`, unloaded
payloads, lower collision complexity. Never delete or rewrite files in the shared PVCs to save space.
