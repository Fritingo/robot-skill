#!/usr/bin/env python3
"""Headless Replicator RGB SDG capture template for Isaac Sim 6.x (Kit 110).

Run with:  launch-isaac-sim --python headless_sdg_capture.py --frames 3
"""
import argparse
import os
import signal

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="Headless Replicator RGB capture template")
parser.add_argument("--frames", type=int, default=3, help="number of SDG frames to capture")
parser.add_argument("--width", type=int, default=1280)
parser.add_argument("--height", type=int, default=720)
parser.add_argument("--output-dir", default=os.environ.get("OUTPUT_DIR", ""),
                    help="PNG output directory (default: $OUTPUT_DIR or ~/isaac_outputs)")
args = parser.parse_args()

extra_args = [
    "--/renderer/multiGpu/enabled=false",
    "--/renderer/activeGpu=0",
    "--/exts/omni.kit.telemetry/enabled=false",
]
if os.environ.get("ISAAC_KIT_PORTABLE_ROOT"):
    extra_args += ["--portable-root", os.environ["ISAAC_KIT_PORTABLE_ROOT"]]

simulation_app = SimulationApp({
    "headless": True,
    "width": args.width,
    "height": args.height,
    "renderer": "RayTracedLighting",
    "limit_cpu_threads": int(os.environ.get("ISAAC_CPU_THREADS", "16")),
    "extra_args": extra_args,
})


def _watchdog_kill(signum, frame):
    os.kill(os.getpid(), signal.SIGKILL)


def close_app():
    """SimulationApp.close() can deadlock in carb.tasking while holding the GIL; SIGALRM still fires."""
    previous = signal.signal(signal.SIGALRM, _watchdog_kill)
    signal.alarm(120)
    try:
        simulation_app.close()
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, previous)


try:
    import carb
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import Gf, UsdGeom, UsdLux

    settings = carb.settings.get_settings()
    settings.set("/rtx/rendermode", "RayTracedLighting")
    settings.set("/rtx/post/tonemap/op", 4)  # ACES

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    cube = UsdGeom.Cube.Define(stage, "/World/TargetCube")
    cube.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.5))

    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000.0)
    UsdLux.DistantLight.Define(stage, "/World/DistantLight").CreateIntensityAttr(3000.0)

    with rep.new_layer():
        cam = rep.create.camera(position=(2.5, 2.5, 1.8), look_at=(0.0, 0.0, 0.5))
        rp = rep.create.render_product(cam, (args.width, args.height))
        rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb_annot.attach([rp])

    for _ in range(120):
        simulation_app.update()

    out_dir = args.output_dir or os.path.join(os.path.expanduser("~"), "isaac_outputs")
    os.makedirs(out_dir, exist_ok=True)

    for idx in range(args.frames):
        rep.orchestrator.step(rt_subframes=4)
        rgba = rgb_annot.get_data()
        if rgba is not None and rgba.size > 0:
            out_path = os.path.join(out_dir, f"sdg_rgb_{idx:03d}.png")
            Image.fromarray(rgba[:, :, :3]).save(out_path)
            print(f"[sdg] saved {out_path}", flush=True)
finally:
    close_app()
