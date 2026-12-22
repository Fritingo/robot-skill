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
    exec_active_flag = out_dir / ".gate4_exec_active"
    if stop_flag.exists():
        stop_flag.unlink()
    if exec_active_flag.exists():
        exec_active_flag.unlink()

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
        from pxr import UsdShade

        g_prim = stage.DefinePrim("/World/GroundPlane", "Cube")
        g_xf = UsdGeom.Xformable(g_prim)
        g_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.05))
        g_xf.AddScaleOp().Set(Gf.Vec3f(5.0, 5.0, 0.05))
        UsdPhysics.CollisionAPI.Apply(g_prim)
        floor_mat_path = Sdf.Path("/World/Looks/mat_studio_floor")
        floor_mat = UsdShade.Material.Define(stage, floor_mat_path)
        floor_sh = UsdShade.Shader.Define(stage, floor_mat_path.AppendPath("PreviewSurface"))
        floor_sh.CreateIdAttr("UsdPreviewSurface")
        floor_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.13, 0.15, 0.18))
        floor_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.05)
        floor_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.78)
        floor_mat.CreateSurfaceOutput().ConnectToSource(floor_sh.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(g_prim).Bind(floor_mat)
        UsdGeom.Gprim(g_prim).CreateDisplayColorAttr([Gf.Vec3f(0.13, 0.15, 0.18)])

        ps_prim = stage.GetPrimAtPath("/physicsScene")
        if not ps_prim.IsValid():
            UsdPhysics.Scene.Define(stage, Sdf.Path("/physicsScene"))
            ps_prim = stage.GetPrimAtPath("/physicsScene")
        physics_scene = PhysxSchema.PhysxSceneAPI.Apply(ps_prim)
        physics_scene.CreateSolverTypeAttr("TGS")
        physics_scene.CreateEnableCCDAttr(True)
        physics_scene.CreateTimeStepsPerSecondAttr(240)

        # Balanced 3-point studio lighting (Dome + warm Key + cool Rim)
        dome = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/DomeLight"))
        dome.CreateIntensityAttr(320.0)
        dome.CreateColorAttr(Gf.Vec3f(0.70, 0.76, 0.88))
        key_light = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/KeyLight"))
        key_light.CreateIntensityAttr(2600.0)
        key_light.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.90))
        key_light.CreateAngleAttr(1.0)
        UsdGeom.XformCommonAPI(key_light).SetRotate(Gf.Vec3f(48.0, -32.0, 20.0))
        rim_light = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/RimLight"))
        rim_light.CreateIntensityAttr(900.0)
        rim_light.CreateColorAttr(Gf.Vec3f(0.75, 0.86, 1.0))
        rim_light.CreateAngleAttr(1.5)
        UsdGeom.XformCommonAPI(rim_light).SetRotate(Gf.Vec3f(-35.0, 145.0, 0.0))

        actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
        joint_names = [j["name"] for j in actuated]
        effort_limits = np.array([float(j.get("effort", 120.0)) for j in actuated], dtype=np.float64)
        actuated_map = {j["name"]: j for j in actuated}

        # Apply calibrated per-link PBR UsdPreviewSurface materials (mesh-level binding only)
        link_pbr = {
            "base_link": ((0.18, 0.20, 0.24), 0.65, 0.35),
            "shoulder_link": ((0.12, 0.14, 0.18), 0.55, 0.38),
            "upper_arm_link": ((0.92, 0.28, 0.04), 0.15, 0.32),
            "elbow_link": ((0.14, 0.16, 0.20), 0.60, 0.34),
            "forearm_link": ((0.76, 0.78, 0.82), 0.65, 0.28),
            "wrist_link": ((0.14, 0.16, 0.20), 0.55, 0.35),
            "flange_link": ((0.85, 0.62, 0.18), 0.75, 0.26),
        }
        pbr_presets = {
            "al6061": ((0.76, 0.78, 0.82), 0.65, 0.28),
            "aluminum": ((0.76, 0.78, 0.82), 0.65, 0.28),
            "ss304": ((0.18, 0.20, 0.24), 0.65, 0.35),
            "steel": ((0.18, 0.20, 0.24), 0.65, 0.35),
            "cfrp": ((0.12, 0.14, 0.18), 0.20, 0.35),
            "brass": ((0.85, 0.62, 0.18), 0.75, 0.26),
            "dark_anodized": ((0.12, 0.14, 0.18), 0.55, 0.38),
            "safety_orange": ((0.92, 0.28, 0.04), 0.15, 0.32),
        }

        link_mats = {
            lk["name"]: lk.get("visual_material") or lk.get("material", "al6061")
            for lk in spec.get("links", [])
        }
        created_mats = {}
        for lk_name, mkey in link_mats.items():
            rgb, met, rgh = link_pbr.get(lk_name, pbr_presets.get(mkey, pbr_presets["al6061"]))
            mpath = Sdf.Path(f"/World/Looks/mat_{lk_name}")
            mat = UsdShade.Material.Define(stage, mpath)
            shader = UsdShade.Shader.Define(stage, mpath.AppendPath("PreviewSurface"))
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(met))
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rgh))
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            created_mats[lk_name] = (mat, rgb)

            # Overwrite any existing imported material shader inputs and disconnect textures
            existing_sh_path = Sdf.Path(f"{prim_path}/Materials/mat_{lk_name}/PreviewSurface")
            existing_sh_prim = stage.GetPrimAtPath(existing_sh_path)
            if existing_sh_prim.IsValid():
                esh = UsdShade.Shader(existing_sh_prim)
                for tex_in in ("ColorTexture", "NormalTexture", "diffuseColor", "normal"):
                    inp = esh.GetInput(tex_in)
                    if inp and inp.HasConnectedSource():
                        inp.DisconnectSource()
                esh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
                esh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(met))
                esh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rgh))

        for prim in stage.Traverse():
            if not prim.GetPath().HasPrefix(Sdf.Path(prim_path)):
                continue
            if prim.IsA(UsdGeom.Mesh):
                p = prim.GetParent()
                while p.IsValid() and p.GetPath() != Sdf.Path(prim_path):
                    if p.GetName() in created_mats:
                        mat, rgb = created_mats[p.GetName()]
                        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)
                        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
                        break
                    p = p.GetParent()

        # Spawn visible crimson metallic obstacle pillar matching spec["gate4_obstacle"]
        obs = spec.get("gate4_obstacle")
        if obs:
            oc = obs.get("center", [0.38, 0.0, 0.36])
            osize = obs.get("size", [0.09, 0.09, 0.72])
            op = stage.DefinePrim("/World/ObstaclePillar", "Cube")
            oxf = UsdGeom.Xformable(op)
            oxf.AddTranslateOp().Set(Gf.Vec3d(*oc))
            oxf.AddScaleOp().Set(Gf.Vec3f(osize[0] * 0.5, osize[1] * 0.5, osize[2] * 0.5))
            UsdPhysics.CollisionAPI.Apply(op)
            obs_mat_path = Sdf.Path("/World/Looks/mat_obstacle_pillar")
            obs_mat = UsdShade.Material.Define(stage, obs_mat_path)
            obs_sh = UsdShade.Shader.Define(stage, obs_mat_path.AppendPath("PreviewSurface"))
            obs_sh.CreateIdAttr("UsdPreviewSurface")
            obs_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.78, 0.10, 0.12))
            obs_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.60)
            obs_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
            obs_mat.CreateSurfaceOutput().ConnectToSource(obs_sh.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(op).Bind(obs_mat)
            UsdGeom.Gprim(op).CreateDisplayColorAttr([Gf.Vec3f(0.78, 0.10, 0.12)])

        # Spawn 3 physically grounded workstation pedestals under gate4_joint_targets[0..2] (ZERO floating spheres!)
        script_dir = str(Path(__file__).resolve().parent)
        if script_dir not in sys.path:
            sys.path.insert(0, script_dir)
        from gate2_kinematics_inertia import urdf_fk

        base_link = spec["links"][0]["name"]
        tip_link = spec.get("tool0", {}).get("name", spec["links"][-1]["name"])
        marker_colors = [
            (0.90, 0.16, 0.16),  # Red
            (0.10, 0.78, 0.34),  # Emerald Green
            (0.14, 0.42, 0.92),  # Cobalt Blue
        ]
        col_mpath = Sdf.Path("/World/Looks/mat_pedestal_steel")
        col_mat = UsdShade.Material.Define(stage, col_mpath)
        col_sh = UsdShade.Shader.Define(stage, col_mpath.AppendPath("PreviewSurface"))
        col_sh.CreateIdAttr("UsdPreviewSurface")
        col_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.18, 0.20, 0.24))
        col_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.70)
        col_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.36)
        col_mat.CreateSurfaceOutput().ConnectToSource(col_sh.ConnectableAPI(), "surface")

        all_targets = spec.get("gate4_joint_targets", [])
        station_indices = [i for i in (0, 2, 3) if i < len(all_targets)]
        for s_idx, t_idx in enumerate(station_indices):
            tgt_q = all_targets[t_idx]
            _, tf_tgt = urdf_fk(Path(args.urdf), dict(zip(joint_names, tgt_q)), base_link, tip_link)
            pos = tf_tgt[:3, 3]
            px, py, ee_z = float(pos[0]), float(pos[1]), float(pos[2])
            ped_h = max(0.12, ee_z - 0.045)
            rgb = marker_colors[s_idx % len(marker_colors)]

            # Solid grounded steel column (z=0.0 -> ped_h - 0.015)
            cp = stage.DefinePrim(f"/World/StationCol_{s_idx}", "Cylinder")
            c_geom = UsdGeom.Cylinder(cp)
            c_geom.CreateRadiusAttr(0.045)
            c_geom.CreateHeightAttr(ped_h - 0.015)
            UsdGeom.Xformable(cp).AddTranslateOp().Set(Gf.Vec3d(px, py, (ped_h - 0.015) * 0.5))
            UsdPhysics.CollisionAPI.Apply(cp)
            UsdShade.MaterialBindingAPI.Apply(cp).Bind(col_mat)

            # Color-coded anodized top pad seated flush on column
            pp = stage.DefinePrim(f"/World/StationPad_{s_idx}", "Cylinder")
            p_geom = UsdGeom.Cylinder(pp)
            p_geom.CreateRadiusAttr(0.056)
            p_geom.CreateHeightAttr(0.015)
            UsdGeom.Xformable(pp).AddTranslateOp().Set(Gf.Vec3d(px, py, ped_h - 0.0075))
            UsdPhysics.CollisionAPI.Apply(pp)
            m_path = Sdf.Path(f"/World/Looks/mat_target_{s_idx}")
            m_mat = UsdShade.Material.Define(stage, m_path)
            m_sh = UsdShade.Shader.Define(stage, m_path.AppendPath("PreviewSurface"))
            m_sh.CreateIdAttr("UsdPreviewSurface")
            m_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            m_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.35)
            m_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.30)
            m_mat.CreateSurfaceOutput().ConnectToSource(m_sh.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(pp).Bind(m_mat)
            UsdGeom.Gprim(pp).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])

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
            eye=np.array([1.50, -1.15, 0.92]),
            target=np.array([0.26, 0.0, 0.36]),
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
            exec_active = exec_active_flag.exists()
            do_render = exec_active and (step_idx % 10 == 0)
            world.step(render=do_render)
            sim_t += dt
            step_idx += 1

            q_meas = robot.get_joint_positions()
            qd_meas = robot.get_joint_velocities()
            eff = robot.get_measured_joint_efforts()
            if step_idx > 5 and eff is not None and len(eff) == len(effort_limits):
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

            if do_render and vp is not None and frame_idx < 360:
                capture_viewport_to_file(vp, str(frames_dir / f"frame_{frame_idx:04d}.png"))
                frame_idx += 1

        # Copy 3 evenly spaced keyframes covering the full 4-station sequence
        import shutil
        if frame_idx >= 5:
            for label, frac in (("gate4_key_left.png", 0.20), ("gate4_key_transit.png", 0.50), ("gate4_key_right.png", 0.80)):
                idx = min(frame_idx - 1, max(0, int(frame_idx * frac)))
                src = frames_dir / f"frame_{idx:04d}.png"
                if src.is_file():
                    shutil.copy2(src, out_dir / label)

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
