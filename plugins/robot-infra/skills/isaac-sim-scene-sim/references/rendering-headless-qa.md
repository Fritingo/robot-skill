# Headless Rendering & QA Gate

## 1. Mandatory Lighting & Tonemapping

Headless frames render completely black if lights are missing or tonemapping is unconfigured:

```python
import carb
from pxr import UsdLux

settings = carb.settings.get_settings()
settings.set("/rtx/rendermode", "RayTracedLighting")
settings.set("/rtx/post/tonemap/op", 4)  # ACES

UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000.0)
UsdLux.DistantLight.Define(stage, "/World/DistantLight").CreateIntensityAttr(3000.0)
```

## 2. Warm-up & Frame Capture

- Run **120 warm-up updates** (`simulation_app.update()`) before calling `timeline.play()` or
  capturing frames so RTX shaders, materials, and OmniGraph initialize.
- For viewport capture:
  ```python
  from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
  capture_viewport_to_file(get_active_viewport(), out_path)
  ```
  Run a few `simulation_app.update()` ticks after `capture_viewport_to_file` so the async write
  flushes to disk before `close_app()`.

## 3. QA Gate Checklist

Run automated checks:
```bash
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --script my_sim.py
python3 ../robot-infra-orchestrator/scripts/validate_isaac_ros.py --image "$HOME/isaac_outputs/frame.png"
```

Visual inspection criteria:
- No black or solid-color frames.
- No missing asset textures or unlit geometry.
- Subject is framed and unoccluded; scale is readable.
- Simulation ran >= 3 s of physics (e.g. 180+ steps at 60 Hz) when claiming physical behavior.
