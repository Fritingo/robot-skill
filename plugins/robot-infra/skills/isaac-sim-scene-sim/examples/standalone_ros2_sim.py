#!/usr/bin/env python3
"""Standalone Isaac Sim 6.x + ROS 2 Jazzy template for the robot-infra Pod.

Run with:  ISAAC_ENABLE_ROS2_BRIDGE=1 launch-isaac-sim --python standalone_ros2_sim.py --steps 600 --capture-frame
Prerequisites: shared Isaac PVC mounted (read-only). `ISAAC_ENABLE_ROS2_BRIDGE=1` strips
`/opt/ros/*` from `LD_LIBRARY_PATH`/`AMENT_PREFIX_PATH` to prevent Jazzy ABI clashes while keeping
`FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastdds-localhost.xml` and
`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

What it does: starts SimulationApp first (read-only-PVC safe), builds a PhysicsScene, a ground, one
falling rigid sphere and lights, creates a play-gated ROS 2 clock publisher, plays, then optionally
captures one frame and closes with a SIGALRM watchdog.
"""
import argparse
import os
import signal

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="Isaac Sim + ROS 2 clock template")
parser.add_argument("--steps", type=int, default=600, help="app updates to run after play")
parser.add_argument("--width", type=int, default=1280)
parser.add_argument("--height", type=int, default=720)
parser.add_argument("--capture-frame", action="store_true", help="save one PNG after warm-up")
parser.add_argument("--output-dir", default=os.environ.get("OUTPUT_DIR", ""),
                    help="PNG output directory (default: $OUTPUT_DIR or ~/isaac_outputs)")
parser.add_argument("--ros-domain-id", default=os.environ.get("ROS_DOMAIN_ID", ""))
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
    import omni.graph.core as og
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.utils import app as app_utils
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, PhysxSchema

    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

    settings = carb.settings.get_settings()
    settings.set("/rtx/rendermode", "RayTracedLighting")
    settings.set("/rtx/post/tonemap/op", 4)  # ACES

    assets_root = get_assets_root_path()  # honors ISAACSIM_ASSET_ROOT (offline pack)
    print(f"[sim] assets root: {assets_root}", flush=True)

    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")

    # Physics scene first: a missing scene is the top cause of first-play hangs.
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    px_scene = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px_scene.CreateEnableCCDAttr().Set(True)
    px_scene.CreateEnableStabilizationAttr().Set(True)
    px_scene.CreateSolverTypeAttr().Set("TGS")
    px_scene.CreateTimeStepsPerSecondAttr().Set(60)

    # Static ground: translate first, then scale; CollisionAPI only (no RigidBodyAPI).
    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5))
    ground.AddScaleOp().Set(Gf.Vec3d(10.0, 10.0, 0.5))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    # Dynamic body to prove physics runs.
    ball = UsdGeom.Sphere.Define(stage, "/World/Ball")
    ball.CreateRadiusAttr(0.25)
    ball.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 2.0))
    UsdPhysics.CollisionAPI.Apply(ball.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(ball.GetPrim())
    UsdPhysics.MassAPI.Apply(ball.GetPrim()).CreateMassAttr(1.0)

    # Lights: without both, headless frames are black.
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000.0)
    UsdLux.DistantLight.Define(stage, "/World/DistantLight").CreateIntensityAttr(3000.0)

    # Play-gated ROS 2 clock: topics exist only while the timeline plays.
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/World/ROS2Clock", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ],
            keys.SET_VALUES: [("PublishClock.inputs:topicName", "/clock")],
        },
    )

    for _ in range(120):  # renderer and graph warm-up
        simulation_app.update()

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    print("[sim] playing; in another shell run: ros2 topic echo /clock", flush=True)

    captured = False
    for step in range(args.steps):
        simulation_app.update()
        if args.capture_frame and not captured and step >= 120:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport

            out_dir = args.output_dir or os.path.join(os.path.expanduser("~"), "isaac_outputs")
            os.makedirs(out_dir, exist_ok=True)
            out_path = os.path.join(out_dir, "standalone_frame.png")
            capture_viewport_to_file(get_active_viewport(), out_path)
            for _ in range(5):
                simulation_app.update()
            print(f"[sim] captured {out_path}", flush=True)
            captured = True

    timeline.stop()
finally:
    close_app()
