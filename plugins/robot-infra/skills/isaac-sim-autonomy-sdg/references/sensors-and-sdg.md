# Sensors & Replicator SDG (Isaac Sim 6.x / Kit 110)

## 1. Sensor Mounting & Activation

- Mount sensors under the robot link prim: `/World/Robot/<link>/sensor_mount`.
- **RTX Camera**: create a USD `Camera` prim, then `rep.create.render_product(cam_path, (w, h))`.
- **RTX LiDAR**: requires `isaacsim.sensors.rtx` and a render product; verify non-empty point cloud.
- **IMU / Contact**: requires `isaacsim.sensors.physics` and `timeline.play()`; verify gravity
  reading (~9.81 m/s^2 on Z when stationary).

## 2. Replicator SDG Pattern

```python
import omni.replicator.core as rep

with rep.new_layer():
    cam = rep.create.camera(position=(2.0, 2.0, 1.5), look_at=(0.0, 0.0, 0.5))
    rp = rep.create.render_product(cam, (1280, 720))
    rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annot.attach([rp])

rep.orchestrator.step(rt_subframes=4)
data = rgb_annot.get_data()  # numpy RGBA uint8 array
```

Rules:
- Attach all annotators **before** `rep.orchestrator.run()` or `rep.orchestrator.step()`.
- Isolate randomizers in `with rep.new_layer():` so scene USD stays clean.
- Sample from nominal values on each reset; never apply incremental offsets.
- For disk output, use `rep.WriterRegistry.get("BasicWriter")` initialized with `output_dir` and
  `rgb=True` (and `distance_to_image_plane=True` if depth is needed).

## 3. Air-Gap & VLM Captioning Constraints

- **Offline Assets**: Use `isaac-assets-rox` mounted at `/opt/isaac-assets` (`ISAACSIM_ASSET_ROOT`, legacy fallback `/opt/isaac-sim-assets`);
  never use `s3://` or `omniverse://` URIs in air-gapped Pods.
- **VLM Scene Captioning**: `vlm-scene-captioning` (from `IsaacSim/main`) requires an internal/local
  VLM endpoint in air-gapped environments; external cloud VLM APIs are unreachable.
