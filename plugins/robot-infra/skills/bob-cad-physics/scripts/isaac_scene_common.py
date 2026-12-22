#!/usr/bin/env python3
"""Shared Isaac Sim 6.2 scene, PBR material, lighting, and finite-drive helpers.

Pure-Python helpers (`LINK_PBR_OVERRIDES`, `PBR_PRESETS`, `resolve_station_indices`,
`extract_validated_drive_params`) are importable on hosts without Omniverse/pxr so
unit tests can validate SSOT invariants directly.
"""
from __future__ import annotations

from typing import Any

# Calibrated industrial palette (diffuse RGB, metallic, roughness)
LINK_PBR_OVERRIDES: dict[str, tuple[tuple[float, float, float], float, float]] = {
    "base_link": ((0.22, 0.25, 0.30), 0.70, 0.34),       # Dark machined gunmetal steel
    "shoulder_link": ((0.13, 0.15, 0.19), 0.60, 0.36),   # Dark anodized aluminum
    "upper_arm_link": ((0.92, 0.30, 0.05), 0.18, 0.32),  # Industrial safety orange
    "elbow_link": ((0.22, 0.25, 0.30), 0.70, 0.34),      # Dark machined gunmetal steel
    "forearm_link": ((0.74, 0.77, 0.81), 0.65, 0.28),    # Brushed aluminum
    "wrist_link": ((0.13, 0.15, 0.19), 0.60, 0.35),      # Dark anodized aluminum
    "flange_link": ((0.84, 0.62, 0.20), 0.78, 0.25),     # Machined brass
}

PBR_PRESETS: dict[str, tuple[tuple[float, float, float], float, float]] = {
    "al6061": ((0.74, 0.77, 0.81), 0.65, 0.28),
    "aluminum": ((0.74, 0.77, 0.81), 0.65, 0.28),
    "ss304": ((0.22, 0.25, 0.30), 0.70, 0.34),
    "steel": ((0.22, 0.25, 0.30), 0.70, 0.34),
    "cfrp": ((0.12, 0.14, 0.18), 0.20, 0.35),
    "brass": ((0.84, 0.62, 0.20), 0.78, 0.25),
    "dark_anodized": ((0.13, 0.15, 0.19), 0.60, 0.36),
    "safety_orange": ((0.92, 0.30, 0.05), 0.18, 0.32),
}


def point_to_aabb_clearance_mm(
    point_xyz: tuple[float, float, float] | list[float],
    box_center: tuple[float, float, float] | list[float],
    box_size: tuple[float, float, float] | list[float],
) -> float:
    """Return exact Euclidean distance (mm) from a 3D point to an axis-aligned box (0.0 if inside)."""
    sq = 0.0
    for p, c, s in zip(point_xyz, box_center, box_size):
        half = 0.5 * float(s)
        d = max(abs(float(p) - float(c)) - half, 0.0)
        sq += d * d
    return (sq ** 0.5) * 1000.0


def resolve_station_indices(spec: dict[str, Any]) -> list[int]:
    """Return valid Gate 4 workstation target indices from spec (default [0, 2, 3])."""
    targets = spec.get("gate4_joint_targets", [])
    raw = spec.get("gate4_station_indices", [0, 2, 3])
    return [int(i) for i in raw if 0 <= int(i) < len(targets)]


def extract_validated_drive_params(
    spec: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[float], list[float], list[float], list[float]]:
    """Validate finite joint drive gains, armature, and effort limits from robot spec."""
    actuated = [j for j in spec.get("joints", []) if j.get("type", "revolute") != "fixed"]
    kps: list[float] = []
    kds: list[float] = []
    armatures: list[float] = []
    efforts: list[float] = []
    for jspec in actuated:
        name = jspec.get("name", "<unnamed>")
        kp = float(jspec.get("kp", 1200.0))
        kd = float(jspec.get("kd", 80.0))
        arm = float(jspec.get("armature", 0.05))
        eff = float(jspec.get("effort", 120.0))
        if kp <= 0.0 or kp > 1e5:
            raise ValueError(f"joint {name}: kp={kp} must be in (0, 1e5]")
        if kd < 0.0:
            raise ValueError(f"joint {name}: kd={kd} must be >= 0")
        if arm <= 0.0:
            raise ValueError(f"joint {name}: armature={arm} must be > 0")
        if eff <= 0.0:
            raise ValueError(f"joint {name}: effort={eff} must be > 0")
        kps.append(kp)
        kds.append(kd)
        armatures.append(arm)
        efforts.append(eff)
    return actuated, kps, kds, armatures, efforts


def configure_physx_tgs_and_ground(stage: Any, add_workcell_plate: bool = False) -> None:
    """Create local air-gap studio floor, optional flush optical baseplate, and PhysX TGS."""
    from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade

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

    if add_workcell_plate:
        bp = stage.DefinePrim("/World/WorkcellBaseplate", "Cube")
        bp_xf = UsdGeom.Xformable(bp)
        # Flush inset at z=-0.006..0.0 so robot base and pedestals sit at z=0 with zero penetration
        bp_xf.AddTranslateOp().Set(Gf.Vec3d(0.25, 0.0, -0.0029))
        bp_xf.AddScaleOp().Set(Gf.Vec3f(0.475, 0.475, 0.003))
        bp_mpath = Sdf.Path("/World/Looks/mat_workcell_plate")
        bp_mat = UsdShade.Material.Define(stage, bp_mpath)
        bp_sh = UsdShade.Shader.Define(stage, bp_mpath.AppendPath("PreviewSurface"))
        bp_sh.CreateIdAttr("UsdPreviewSurface")
        bp_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.10, 0.11, 0.14))
        bp_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.72)
        bp_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.42)
        bp_mat.CreateSurfaceOutput().ConnectToSource(bp_sh.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(bp).Bind(bp_mat)
        UsdGeom.Gprim(bp).CreateDisplayColorAttr([Gf.Vec3f(0.10, 0.11, 0.14)])

    ps_prim = stage.GetPrimAtPath("/physicsScene")
    if not ps_prim.IsValid():
        UsdPhysics.Scene.Define(stage, Sdf.Path("/physicsScene"))
        ps_prim = stage.GetPrimAtPath("/physicsScene")
    physics_scene = PhysxSchema.PhysxSceneAPI.Apply(ps_prim)
    physics_scene.CreateSolverTypeAttr("TGS")
    physics_scene.CreateEnableCCDAttr(True)
    physics_scene.CreateTimeStepsPerSecondAttr(240)


def setup_three_point_lighting(stage: Any) -> None:
    """Configure balanced 3-point studio lighting (Dome + warm Key + cool Rim)."""
    from pxr import Gf, Sdf, UsdGeom, UsdLux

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


def apply_link_pbr_materials(stage: Any, prim_path: str, spec: dict[str, Any]) -> None:
    """Bind calibrated PBR UsdPreviewSurface materials directly on Mesh & Subset prims."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    link_mats = {
        lk["name"]: lk.get("visual_material") or lk.get("material", "al6061")
        for lk in spec.get("links", [])
    }
    created_mats: dict[str, tuple[Any, tuple[float, float, float]]] = {}
    for lk_name, mkey in link_mats.items():
        rgb, met, rgh = LINK_PBR_OVERRIDES.get(
            lk_name, PBR_PRESETS.get(mkey, PBR_PRESETS["al6061"])
        )
        mpath = Sdf.Path(f"/World/Looks/mat_{lk_name}")
        mat = UsdShade.Material.Define(stage, mpath)
        shader = UsdShade.Shader.Define(stage, mpath.AppendPath("PreviewSurface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(met))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rgh))
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        created_mats[lk_name] = (mat, rgb)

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

    root = Sdf.Path(prim_path)
    for prim in stage.Traverse():
        if not prim.GetPath().HasPrefix(root):
            continue
        if prim.IsA(UsdShade.Shader):
            sp = str(prim.GetPath())
            for lk_name, (_, rgb) in created_mats.items():
                if lk_name in sp:
                    mkey = link_mats.get(lk_name, "al6061")
                    _, met, rgh = LINK_PBR_OVERRIDES.get(
                        lk_name, PBR_PRESETS.get(mkey, PBR_PRESETS["al6061"])
                    )
                    sh = UsdShade.Shader(prim)
                    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
                    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(met))
                    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rgh))
                    break
        elif prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Subset):
            p = prim.GetParent()
            while p.IsValid() and p.GetPath() != root:
                if p.GetName() in created_mats:
                    mat, rgb = created_mats[p.GetName()]
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                        mat, UsdShade.Tokens.strongerThanDescendants
                    )
                    if prim.IsA(UsdGeom.Mesh):
                        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
                    break
                p = p.GetParent()


def apply_finite_joint_drives(
    stage: Any,
    art_prim: Any,
    spec: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[float], list[float], list[float], list[float]]:
    """Configure PhysX articulation iterations, finite PD drives, armature, and friction."""
    from pxr import PhysxSchema, UsdPhysics

    physx_art = PhysxSchema.PhysxArticulationAPI.Apply(art_prim)
    physx_art.CreateSolverPositionIterationCountAttr(24)
    physx_art.CreateSolverVelocityIterationCountAttr(8)

    actuated, kps, kds, armatures, efforts = extract_validated_drive_params(spec)
    actuated_map = {j["name"]: j for j in actuated}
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
    return actuated, kps, kds, armatures, efforts
