#!/usr/bin/env python3
"""Gate 4 (Isaac Sim 6.2 side): Real-time PhysX TGS + ROS 2 Jazzy bridge + video capture.

Publishes /clock and /joint_states, subscribes to /joint_command (sensor_msgs/JointState),
records joint tracking & effort telemetry + RTX RGB frames -> H.264 MP4 & preview GIF.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml


def _sigalrm_handler(signum, frame):
    os._exit(0)


signal.signal(signal.SIGALRM, _sigalrm_handler)


def _parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description="Gate 4: Isaac Sim 6.2 ROS 2 Jazzy bridge")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--max-seconds", type=float, default=120.0)
    return parser.parse_args(argv)


def main() -> int:
    args = _parse_args()
    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir)
    frames_dir = out_dir / "gate4_frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    stop_flag = out_dir / ".gate4_done"
    if stop_flag.exists():
        stop_flag.unlink()

    from isaacsim import SimulationApp

    extra_args = []
    portable = os.environ.get("ISAAC_KIT_PORTABLE_ROOT")
    if portable:
        extra_args.extend(["--portable-root", portable])

    sim_app = SimulationApp(
        {
            "headless": True,
            "width": 1280,
            "height": 720,
            "renderer": "RayTracedLighting",
            "extra_args": extra_args,
        }
    )

    try:
        import omni.kit.app
        ext_mgr = omni.kit.app.get_app().get_extension_manager()
        ext_mgr.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)
        ext_mgr.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
        for _ in range(3):
            sim_app.update()

        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics

        import rclpy
        from rclpy.node import Node
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState

        usd_out_dir = out_dir / "isaac_usd"
        usd_out_dir.mkdir(parents=True, exist_ok=True)
        config = URDFImporterConfig()
        config.urdf_path = os.path.normpath(str(Path(args.urdf).resolve()))
        config.usd_path = os.path.normpath(str(usd_out_dir))
        config.merge_fixed_joints = False
        importer = URDFImporter()
        importer.config = config
        output_usd = os.path.normpath(importer.import_urdf())
        omni.usd.get_context().open_stage(output_usd)
        for _ in range(3):
            sim_app.update()

        stage = omni.usd.get_context().get_stage()
        prim_path = f"/{spec['robot_name']}"
        art_prim = stage.GetPrimAtPath(prim_path)
        if not art_prim.IsValid():
            raise RuntimeError(f"Imported robot prim not found at {prim_path}")
        if art_prim.GetVariantSets().HasVariantSet("Physics"):
            art_prim.GetVariantSet("Physics").SetVariantSelection("physx")

        dt = 1.0 / 240.0
        world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=1.0 / 20.0)
        g_prim = stage.DefinePrim("/World/GroundPlane", "Cube")
        g_xf = UsdGeom.Xformable(g_prim)
        g_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.05))
        g_xf.AddScaleOp().Set(Gf.Vec3f(5.0, 5.0, 0.05))
        UsdPhysics.CollisionAPI.Apply(g_prim)
        UsdGeom.Gprim(g_prim).CreateDisplayColorAttr([Gf.Vec3f(0.24, 0.26, 0.30)])

        ps_prim = stage.GetPrimAtPath("/physicsScene")
        if not ps_prim.IsValid():
            UsdPhysics.Scene.Define(stage, Sdf.Path("/physicsScene"))
            ps_prim = stage.GetPrimAtPath("/physicsScene")
        physics_scene = PhysxSchema.PhysxSceneAPI.Apply(ps_prim)
        physics_scene.CreateSolverTypeAttr("TGS")
        physics_scene.CreateEnableCCDAttr(True)
        physics_scene.CreateTimeStepsPerSecondAttr(240)

        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
        dome.CreateIntensityAttr(1000.0)
        dome.CreateColorAttr(Gf.Vec3f(0.86, 0.91, 0.98))
        sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/SunLight"))
        sun.CreateIntensityAttr(2400.0)
        UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(42.0, -28.0, 15.0))

        actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
        joint_names = [j["name"] for j in actuated]
        effort_limits = np.array([float(j.get("effort", 120.0)) for j in actuated], dtype=np.float64)
        actuated_map = {j["name"]: j for j in actuated}

        # Bind crisp PBR UsdPreviewSurface materials
        pbr_presets = {
            "al6061": ((0.72, 0.75, 0.80), 0.90, 0.28),
            "aluminum": ((0.72, 0.75, 0.80), 0.90, 0.28),
            "ss304": ((0.58, 0.61, 0.66), 0.95, 0.22),
            "steel": ((0.45, 0.48, 0.52), 0.95, 0.30),
            "cfrp": ((0.12, 0.13, 0.15), 0.20, 0.35),
            "brass": ((0.85, 0.65, 0.22), 0.95, 0.24),
            "dark_anodized": ((0.14, 0.17, 0.22), 0.85, 0.32),
            "safety_orange": ((0.90, 0.33, 0.06), 0.22, 0.38),
        }
        from pxr import UsdShade

        link_mats = {
            lk["name"]: lk.get("visual_material") or lk.get("material", "al6061")
            for lk in spec.get("links", [])
        }
        created_mats = {}
        for lk_name, mkey in link_mats.items():
            rgb, met, rgh = pbr_presets.get(mkey, pbr_presets["al6061"])
            mpath = Sdf.Path(f"/World/Looks/mat_{lk_name}")
            mat = UsdShade.Material.Define(stage, mpath)
            shader = UsdShade.Shader.Define(stage, mpath.AppendPath("PreviewSurface"))
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(met))
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rgh))
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            created_mats[lk_name] = mat
        for prim in stage.Traverse():
            if not prim.GetPath().HasPrefix(Sdf.Path(prim_path)):
                continue
            if prim.GetName() in created_mats:
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    created_mats[prim.GetName()],
                    bindingStrength=UsdShade.Tokens.strongerThanDescendants,
                )
            elif prim.IsA(UsdGeom.Mesh):
                p = prim.GetParent()
                while p.IsValid() and p.GetPath() != Sdf.Path(prim_path):
                    if p.GetName() in created_mats:
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                            created_mats[p.GetName()],
                            bindingStrength=UsdShade.Tokens.strongerThanDescendants,
                        )
                        rgb, _, _ = pbr_presets.get(link_mats[p.GetName()], pbr_presets["al6061"])
                        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
                        break
                    p = p.GetParent()

        # Spawn visible obstacle pillar matching spec["gate4_obstacle"]
        obs = spec.get("gate4_obstacle")
        if obs:
            oc = obs.get("center", [0.32, 0.0, 0.42])
            osize = obs.get("size", [0.08, 0.08, 0.84])
            op = stage.DefinePrim("/World/ObstaclePillar", "Cube")
            oxf = UsdGeom.Xformable(op)
            oxf.AddTranslateOp().Set(Gf.Vec3d(*oc))
            oxf.AddScaleOp().Set(Gf.Vec3f(osize[0] * 0.5, osize[1] * 0.5, osize[2] * 0.5))
            UsdPhysics.CollisionAPI.Apply(op)
            UsdGeom.Gprim(op).CreateDisplayColorAttr([Gf.Vec3f(0.82, 0.14, 0.16)])

        physx_art = PhysxSchema.PhysxArticulationAPI.Apply(art_prim)
        physx_art.CreateSolverPositionIterationCountAttr(24)
        physx_art.CreateSolverVelocityIterationCountAttr(8)

        applied_kps = [float(j.get("kp", 1200.0)) for j in actuated]
        applied_kds = [float(j.get("kd", 80.0)) for j in actuated]
        for prim in stage.Traverse():
            if prim.GetName() in actuated_map:
                jspec = actuated_map[prim.GetName()]
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive.GetTypeAttr().Set("force")
                drive.GetStiffnessAttr().Set(float(jspec.get("kp", 1200.0)))
                drive.GetDampingAttr().Set(float(jspec.get("kd", 80.0)))
                drive.GetMaxForceAttr().Set(float(jspec.get("effort", 120.0)))
                pj = PhysxSchema.PhysxJointAPI.Apply(prim)
                pj.CreateArmatureAttr(float(jspec.get("armature", 0.05)))
                pj.CreateJointFrictionAttr(float(jspec.get("friction", 0.1)))

        robot = world.scene.add(SingleArticulation(prim_path=prim_path, name=spec["robot_name"]))
        world.reset()
        ctrl = robot.get_articulation_controller()
        ctrl.set_gains(
            kps=np.array(applied_kps, dtype=np.float64),
            kds=np.array(applied_kds, dtype=np.float64),
        )
        ctrl.set_max_efforts(effort_limits)

        home_q = np.array(spec.get("home_q", [0.0] * len(joint_names)), dtype=np.float64)
        robot.set_joint_positions(home_q)
        target_q = home_q.copy()

        set_camera_view(
            eye=np.array([1.75, -1.65, 1.15]),
            target=np.array([0.08, 0.05, 0.52]),
            camera_prim_path="/OmniverseKit_Persp",
        )

        # Initialize ROS 2 bridge node
        rclpy.init()
        node = Node("gate4_isaac_bridge")
        pub_clock = node.create_publisher(Clock, "/clock", 10)
        pub_js = node.create_publisher(JointState, "/joint_states", 10)

        def _on_cmd(msg: JointState) -> None:
            nonlocal target_q
            if msg.position and msg.name:
                name_to_idx = {n: i for i, n in enumerate(joint_names)}
                for n, p in zip(msg.name, msg.position):
                    if n in name_to_idx:
                        target_q[name_to_idx[n]] = float(p)
            elif len(msg.position) == len(joint_names):
                target_q = np.array(msg.position, dtype=np.float64)

        node.create_subscription(JointState, "/joint_command", _on_cmd, 10)

        import omni.kit.viewport.utility as vp_util
        from omni.kit.viewport.utility import capture_viewport_to_file

        vp = vp_util.get_active_viewport()

        # Mark bridge ready
        ready_flag = out_dir / ".gate4_ready"
        ready_flag.write_text("ready\n", encoding="utf-8")

        sim_t = 0.0
        start_wall = time.monotonic()
        frame_idx = 0
        sq_errs = []
        max_sat = 0.0
        step_idx = 0

        while not stop_flag.exists() and (time.monotonic() - start_wall) < args.max_seconds:
            robot.apply_action(ArticulationAction(joint_positions=target_q))
            do_render = (step_idx % 12 == 0)
            world.step(render=do_render)
            sim_t += dt
            step_idx += 1

            q_meas = robot.get_joint_positions()
            qd_meas = robot.get_joint_velocities()
            eff = robot.get_measured_joint_efforts()
            if eff is not None and len(eff) == len(effort_limits):
                sat = float(np.max(np.abs(eff) / np.maximum(effort_limits, 1e-6)))
                max_sat = max(max_sat, sat)
            sq_errs.append((q_meas - target_q) ** 2)

            # Publish /clock and /joint_states every 4 steps (60 Hz)
            if step_idx % 4 == 0:
                sec = int(sim_t)
                nanosec = int((sim_t - sec) * 1e9)
                clk = Clock()
                clk.clock.sec = sec
                clk.clock.nanosec = nanosec
                pub_clock.publish(clk)

                js = JointState()
                js.header.stamp = node.get_clock().now().to_msg()
                js.name = joint_names
                js.position = [float(x) for x in q_meas]
                js.velocity = [float(x) for x in qd_meas]
                if eff is not None and len(eff) == len(joint_names):
                    js.effort = [float(x) for x in eff]
                pub_js.publish(js)
                rclpy.spin_once(node, timeout_sec=0.0)

            if do_render and vp is not None and frame_idx < 240:
                capture_viewport_to_file(vp, str(frames_dir / f"frame_{frame_idx:04d}.png"))
                frame_idx += 1

        rmse = float(np.sqrt(np.mean(np.asarray(sq_errs)))) if sq_errs else 0.0
        mp4_path = out_dir / "gate4_closed_loop.mp4"
        gif_path = out_dir / "gate4_closed_loop_preview.gif"
        if frame_idx >= 5:
            subprocess.run(
                [
                    "ffmpeg", "-y", "-framerate", "20",
                    "-i", str(frames_dir / "frame_%04d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26",
                    str(mp4_path),
                ],
                capture_output=True,
                check=False,
            )
            subprocess.run(
                [
                    "ffmpeg", "-y", "-i", str(mp4_path),
                    "-vf", "fps=10,scale=640:-1:flags=lanczos",
                    str(gif_path),
                ],
                capture_output=True,
                check=False,
            )

        telemetry = {
            "sim_time_s": sim_t,
            "frames_captured": frame_idx,
            "joint_tracking_rmse_rad": rmse,
            "max_effort_saturation_ratio": max_sat,
            "mp4": str(mp4_path) if mp4_path.is_file() else None,
            "gif": str(gif_path) if gif_path.is_file() else None,
        }
        (out_dir / "gate4_sim_telemetry.json").write_text(
            json.dumps(telemetry, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(telemetry, indent=2))
        node.destroy_node()
        rclpy.shutdown()
        signal.alarm(5)
        return 0
    finally:
        signal.alarm(5)
        sim_app.close()
        signal.alarm(0)


if __name__ == "__main__":
    raise SystemExit(main())
