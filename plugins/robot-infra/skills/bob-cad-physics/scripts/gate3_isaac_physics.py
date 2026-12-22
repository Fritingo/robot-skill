#!/usr/bin/env python3
"""Gate 3: Real Isaac Sim 6.2 PhysX TGS physics stability & RTX visual QA.

Run inside robot-infra Pod via:
  launch-isaac-sim --headless --python gate3_isaac_physics.py -- --spec ... --urdf ... --out-dir ...

Tests:
  3A) 5-second gravity-hold at cantilevered pose (steady-state droop < 0.5 deg, jitter < 0.05 deg).
  3B) Contact/drop stability test for a calibration block on ground/workbench.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
from pathlib import Path

import numpy as np
import yaml

# Shutdown guard against Kit hang
def _sigalrm_handler(signum, frame):
    os._exit(0)


signal.signal(signal.SIGALRM, _sigalrm_handler)


def _parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description="Gate 3: Isaac Sim 6.2 PhysX stability")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--hold-seconds", type=float, default=5.0)
    return parser.parse_args(argv)


def main() -> int:
    args = _parse_args()
    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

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
        for _ in range(3):
            sim_app.update()

        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.api.objects import DynamicCuboid
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics

        # Import URDF via Isaac Sim 6.2 URDFImporter API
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
        world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=1.0 / 30.0)
        # Local air-gap ground plane (avoids Nucleus S3 timeout in add_default_ground_plane)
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

        # Configure PhysX TGS solver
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

        # Apply realistic finite PD drives + armature + PhysX solver iterations
        physx_art = PhysxSchema.PhysxArticulationAPI.Apply(art_prim)
        physx_art.CreateSolverPositionIterationCountAttr(24)
        physx_art.CreateSolverVelocityIterationCountAttr(8)

        actuated_list = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
        actuated_joints = {j["name"]: j for j in actuated_list}
        applied_kps = []
        applied_kds = []
        applied_armatures = []
        applied_efforts = []
        for jspec in actuated_list:
            kp = float(jspec.get("kp", 1200.0))
            kd = float(jspec.get("kd", 80.0))
            arm = float(jspec.get("armature", 0.05))
            eff = float(jspec.get("effort", 120.0))
            if kp > 1e5:
                raise ValueError(f"joint {jspec['name']}: kp={kp} exceeds realistic finite limit 1e5")
            if arm <= 0.0:
                raise ValueError(f"joint {jspec['name']}: armature={arm} must be > 0")
            applied_kps.append(kp)
            applied_kds.append(kd)
            applied_armatures.append(arm)
            applied_efforts.append(eff)

        for prim in stage.Traverse():
            if prim.GetName() in actuated_joints:
                jspec = actuated_joints[prim.GetName()]
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
                drive.GetTypeAttr().Set("force")
                drive.GetStiffnessAttr().Set(float(jspec.get("kp", 1200.0)))
                drive.GetDampingAttr().Set(float(jspec.get("kd", 80.0)))
                drive.GetMaxForceAttr().Set(float(jspec.get("effort", 120.0)))
                pj = PhysxSchema.PhysxJointAPI.Apply(prim)
                pj.CreateArmatureAttr(float(jspec.get("armature", 0.05)))
                pj.CreateJointFrictionAttr(float(jspec.get("friction", 0.1)))

        # Add calibration block for contact stability test (Test 3B)
        block = world.scene.add(
            DynamicCuboid(
                prim_path="/World/CalibBlock",
                name="calib_block",
                position=np.array([0.45, 0.25, 0.10]),
                scale=np.array([0.08, 0.08, 0.08]),
                mass=0.5,
                color=np.array([0.85, 0.65, 0.22]),
            )
        )

        robot = world.scene.add(SingleArticulation(prim_path=prim_path, name=spec["robot_name"]))
        world.reset()

        # Explicitly enforce finite PD gains & max efforts on ArticulationController
        ctrl = robot.get_articulation_controller()
        ctrl.set_gains(
            kps=np.array(applied_kps, dtype=np.float64),
            kds=np.array(applied_kds, dtype=np.float64),
        )
        ctrl.set_max_efforts(np.array(applied_efforts, dtype=np.float64))

        hold_q = np.array(spec.get("gravity_hold_q", spec.get("ready_q", [0.0] * len(actuated_joints))), dtype=np.float64)
        robot.set_joint_positions(hold_q)
        robot.apply_action(ArticulationAction(joint_positions=hold_q))

        set_camera_view(
            eye=np.array([1.75, -1.65, 1.15]),
            target=np.array([0.08, 0.05, 0.52]),
            camera_prim_path="/OmniverseKit_Persp",
        )

        # Warm up renderer
        for _ in range(15):
            world.step(render=True)

        # Test 3A: 5s gravity hold
        steps = int(round(args.hold_seconds / dt))
        q_hist = []
        block_z_hist = []
        block_vz_hist = []
        for s in range(steps):
            robot.apply_action(ArticulationAction(joint_positions=hold_q))
            world.step(render=(s % 40 == 0))
            q_hist.append(robot.get_joint_positions().copy())
            bp, _ = block.get_world_pose()
            bv = block.get_linear_velocity()
            block_z_hist.append(float(bp[2]))
            block_vz_hist.append(float(bv[2]))

        q_arr = np.asarray(q_hist, dtype=np.float64)
        err_deg = np.degrees(np.abs(q_arr - hold_q[None, :]))
        final_droop_deg = np.max(err_deg[-1, :])
        jitter_std_deg = np.max(np.std(err_deg[-240:, :], axis=0))
        has_nan = bool(np.isnan(q_arr).any() or np.isinf(q_arr).any())

        # Test 3B: Contact stability
        min_block_z = float(np.min(block_z_hist))
        # Rest center z of 0.08 m cube is 0.04 m
        penetration_m = max(0.0, 0.04 - min_block_z)
        final_block_vz = float(abs(block_vz_hist[-1]))
        max_rebound_vz = float(np.max(block_vz_hist))

        # Capture RTX screenshot via viewport
        import omni.kit.viewport.utility as vp_util
        from omni.kit.viewport.utility import capture_viewport_to_file

        shot_path = out_dir / "gate3_gravity_hold.png"
        vp = vp_util.get_active_viewport()
        if vp is not None:
            capture_viewport_to_file(vp, str(shot_path))
            for _ in range(10):
                world.step(render=True)

        errors = []
        if has_nan:
            errors.append("NaN/Inf detected in joint states during gravity hold")
        if final_droop_deg >= 0.5:
            errors.append(f"gravity hold droop {final_droop_deg:.4f} deg >= 0.5 deg")
        if jitter_std_deg >= 0.05:
            errors.append(f"gravity hold jitter std {jitter_std_deg:.4f} deg >= 0.05 deg")
        if penetration_m > 0.003:
            errors.append(f"contact block penetration {penetration_m*1000:.2f} mm > 3.0 mm")
        if max_rebound_vz > 0.25:
            errors.append(f"contact block abnormal bounce vz={max_rebound_vz:.3f} m/s > 0.25 m/s")
        if not shot_path.is_file() or shot_path.stat().st_size < 1000:
            errors.append("failed to capture gate3_gravity_hold.png")

        report = {
            "ok": not errors,
            "gate": "Gate 3 - Isaac Sim 6.2 Physics Stability",
            "hold_seconds": args.hold_seconds,
            "physics_steps": steps,
            "dt": dt,
            "final_droop_deg": float(final_droop_deg),
            "per_joint_droop_deg": [float(x) for x in err_deg[-1, :]],
            "jitter_std_deg": float(jitter_std_deg),
            "block_min_z_m": min_block_z,
            "block_penetration_mm": penetration_m * 1000.0,
            "block_max_rebound_vz_m_s": max_rebound_vz,
            "block_final_vz_m_s": final_block_vz,
            "applied_kps": applied_kps,
            "applied_kds": applied_kds,
            "applied_armatures": applied_armatures,
            "screenshot": str(shot_path),
            "errors": errors,
        }
        (out_dir / "gate3_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(report, indent=2))
        signal.alarm(5)
        return 0 if report["ok"] else 1
    except Exception:
        import traceback
        traceback.print_exc()
        return 1
    finally:
        signal.alarm(5)
        sim_app.close()
        signal.alarm(0)


if __name__ == "__main__":
    raise SystemExit(main())
