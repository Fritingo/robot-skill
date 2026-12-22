#!/usr/bin/env python3
"""Headless Blender 4.5 Bob GLB/STL -> UV + PBR Bake + Convex Collision -> USD.

Integrates Bob procedural material restoration (inspired by upstream bob_import.py),
verifies glTF (Y-up) -> Blender (Z-up) bbox equivalence within <= 0.5 mm,
bakes BaseColor / Roughness / Metallic (via Emit pass) / Normal PNG textures,
builds simplified convex hull collision meshes, and exports USD + JSON report.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import bmesh
import bpy
from mathutils import Vector

MATERIAL_PRESETS: dict[str, dict[str, Any]] = {
    "al6061": {"base": (0.72, 0.74, 0.78, 1.0), "metallic": 0.92, "roughness": 0.28},
    "aluminum": {"base": (0.72, 0.74, 0.78, 1.0), "metallic": 0.92, "roughness": 0.28},
    "ss304": {"base": (0.64, 0.65, 0.67, 1.0), "metallic": 0.96, "roughness": 0.22},
    "steel": {"base": (0.50, 0.52, 0.55, 1.0), "metallic": 0.95, "roughness": 0.30},
    "cfrp": {"base": (0.10, 0.11, 0.12, 1.0), "metallic": 0.15, "roughness": 0.35},
    "brass": {"base": (0.82, 0.64, 0.24, 1.0), "metallic": 0.95, "roughness": 0.24},
    "dark_anodized": {"base": (0.12, 0.14, 0.18, 1.0), "metallic": 0.85, "roughness": 0.32},
    "safety_orange": {"base": (0.88, 0.34, 0.06, 1.0), "metallic": 0.20, "roughness": 0.40},
    "abs": {"base": (0.20, 0.24, 0.30, 1.0), "metallic": 0.0, "roughness": 0.48},
}


def _parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description="Blender 4.5 Bob GLB/STL to PBR USD + Collision")
    parser.add_argument("--spec", required=False, default=None, help="Optional path to JSON spec")
    parser.add_argument("--meshes-dir", required=True, help="Directory containing <link>.glb and <link>.stl")
    parser.add_argument("--gate1-json", required=True, help="Path to gate1_report.json")
    parser.add_argument("--out-dir", required=True, help="Output directory for visual/collision/textures/USD")
    parser.add_argument("--tex-size", type=int, default=512, help="Baked PBR texture resolution")
    parser.add_argument("--bake-samples", type=int, default=4, help="Cycles CPU bake samples")
    return parser.parse_args(argv)


def _clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def _world_bbox(obj: bpy.types.Object) -> tuple[list[float], list[float]]:
    corners = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
    xs = [c.x for c in corners]
    ys = [c.y for c in corners]
    zs = [c.z for c in corners]
    return [min(xs), min(ys), min(zs)], [max(xs), max(ys), max(zs)]


def _build_pbr_material(name: str, preset_key: str) -> bpy.types.Material:
    preset = MATERIAL_PRESETS.get(preset_key, MATERIAL_PRESETS["al6061"])
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = preset["base"]
    bsdf.inputs["Metallic"].default_value = preset["metallic"]
    bsdf.inputs["Roughness"].default_value = preset["roughness"]
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def _bake_pbr_textures(
    obj: bpy.types.Object,
    mat: bpy.types.Material,
    preset_key: str,
    tex_dir: Path,
    link_name: str,
    tex_size: int,
    samples: int,
) -> dict[str, str]:
    """Bake BaseColor, Roughness, Metallic (via EMIT), and Normal maps."""
    preset = MATERIAL_PRESETS.get(preset_key, MATERIAL_PRESETS["al6061"])
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = False

    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj

    # Smart UV unwrap
    if not obj.data.uv_layers:
        obj.data.uv_layers.new(name="UVMap")
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=1.15, island_margin=0.02)
    bpy.ops.object.mode_set(mode="OBJECT")

    nt = mat.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    out_node = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    tex_node = nt.nodes.new("ShaderNodeTexImage")

    baked_paths: dict[str, str] = {}

    def _new_img(suffix: str, non_color: bool = False) -> bpy.types.Image:
        img = bpy.data.images.new(f"{link_name}_{suffix}", width=tex_size, height=tex_size, alpha=False)
        img.colorspace_settings.name = "Non-Color" if non_color else "sRGB"
        tex_node.image = img
        for n in nt.nodes:
            n.select = False
        tex_node.select = True
        nt.nodes.active = tex_node
        return img

    # 1) BaseColor via EMIT pass (clean, lighting-independent)
    emit_node = nt.nodes.new("ShaderNodeEmission")
    emit_node.inputs["Color"].default_value = preset["base"]
    nt.links.new(emit_node.outputs["Emission"], out_node.inputs["Surface"])
    img_base = _new_img("basecolor", non_color=False)
    bpy.ops.object.bake(type="EMIT", margin=4)
    p_base = tex_dir / f"{link_name}_basecolor.png"
    img_base.filepath_raw = str(p_base)
    img_base.file_format = "PNG"
    img_base.save()
    baked_paths["basecolor"] = str(p_base)

    # 2) Metallic via EMIT pass (grayscale)
    m_val = float(preset["metallic"])
    emit_node.inputs["Color"].default_value = (m_val, m_val, m_val, 1.0)
    img_met = _new_img("metallic", non_color=True)
    bpy.ops.object.bake(type="EMIT", margin=4)
    p_met = tex_dir / f"{link_name}_metallic.png"
    img_met.filepath_raw = str(p_met)
    img_met.file_format = "PNG"
    img_met.save()
    baked_paths["metallic"] = str(p_met)

    # 3) Roughness via EMIT pass (grayscale)
    r_val = float(preset["roughness"])
    emit_node.inputs["Color"].default_value = (r_val, r_val, r_val, 1.0)
    img_rgh = _new_img("roughness", non_color=True)
    bpy.ops.object.bake(type="EMIT", margin=4)
    p_rgh = tex_dir / f"{link_name}_roughness.png"
    img_rgh.filepath_raw = str(p_rgh)
    img_rgh.file_format = "PNG"
    img_rgh.save()
    baked_paths["roughness"] = str(p_rgh)

    # Restore BSDF and bake Normal
    nt.links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])
    nt.nodes.remove(emit_node)
    img_nrm = _new_img("normal", non_color=True)
    bpy.ops.object.bake(type="NORMAL", margin=4)
    p_nrm = tex_dir / f"{link_name}_normal.png"
    img_nrm.filepath_raw = str(p_nrm)
    img_nrm.file_format = "PNG"
    img_nrm.save()
    baked_paths["normal"] = str(p_nrm)

    nt.nodes.remove(tex_node)

    # Re-wire baked Image Textures into Principled BSDF for USD UsdPreviewSurface
    n_base = nt.nodes.new("ShaderNodeTexImage")
    n_base.image = bpy.data.images.load(str(p_base), check_existing=True)
    n_base.image.colorspace_settings.name = "sRGB"
    nt.links.new(n_base.outputs["Color"], bsdf.inputs["Base Color"])

    n_met = nt.nodes.new("ShaderNodeTexImage")
    n_met.image = bpy.data.images.load(str(p_met), check_existing=True)
    n_met.image.colorspace_settings.name = "Non-Color"
    nt.links.new(n_met.outputs["Color"], bsdf.inputs["Metallic"])

    n_rgh = nt.nodes.new("ShaderNodeTexImage")
    n_rgh.image = bpy.data.images.load(str(p_rgh), check_existing=True)
    n_rgh.image.colorspace_settings.name = "Non-Color"
    nt.links.new(n_rgh.outputs["Color"], bsdf.inputs["Roughness"])

    n_nrm = nt.nodes.new("ShaderNodeTexImage")
    n_nrm.image = bpy.data.images.load(str(p_nrm), check_existing=True)
    n_nrm.image.colorspace_settings.name = "Non-Color"
    nrm_map = nt.nodes.new("ShaderNodeNormalMap")
    nt.links.new(n_nrm.outputs["Color"], nrm_map.inputs["Color"])
    nt.links.new(nrm_map.outputs["Normal"], bsdf.inputs["Normal"])

    return baked_paths


def _create_convex_collision(src_obj: bpy.types.Object, col_name: str) -> bpy.types.Object:
    mesh_copy = src_obj.data.copy()
    col_obj = bpy.data.objects.new(col_name, mesh_copy)
    bpy.context.scene.collection.objects.link(col_obj)
    col_obj.matrix_world = src_obj.matrix_world.copy()

    bm = bmesh.new()
    bm.from_mesh(col_obj.data)
    res = bmesh.ops.convex_hull(bm, input=bm.verts)
    # Remove interior geometry
    geom_unused = set(bm.verts) | set(bm.edges) | set(bm.faces)
    geom_hull = set(res.get("geom", []))
    to_del = list(geom_unused - geom_hull)
    verts_del = [g for g in to_del if isinstance(g, bmesh.types.BMVert)]
    if verts_del:
        bmesh.ops.delete(bm, geom=verts_del, context="VERTS")
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bm.to_mesh(col_obj.data)
    bm.free()
    col_obj.data.update()
    return col_obj


def main() -> int:
    args = _parse_args()
    gate1 = json.loads(Path(args.gate1_json).read_text(encoding="utf-8"))
    meshes_dir = Path(args.meshes_dir)
    out_dir = Path(args.out_dir)
    vis_dir = out_dir / "visual"
    col_dir = out_dir / "collision"
    tex_dir = out_dir / "textures"
    for d in (vis_dir, col_dir, tex_dir):
        d.mkdir(parents=True, exist_ok=True)

    if args.spec and Path(args.spec).suffix.lower() == ".json":
        spec = json.loads(Path(args.spec).read_text(encoding="utf-8"))
        parts_to_process = list(spec.get("links", [])) + list(spec.get("fixtures", []))
    else:
        parts_to_process = [
            {
                "name": k,
                "material": v.get("material", "al6061"),
                "visual_material": v.get("visual_material") or v.get("material", "al6061"),
            }
            for k, v in gate1.get("parts", {}).items()
        ]
    report_links: dict[str, Any] = {}
    errors: list[str] = []

    for item in parts_to_process:
        name = item["name"]
        mat_key = item.get("visual_material") or item.get("material", "al6061")
        glb_path = meshes_dir / f"{name}.glb"
        if not glb_path.is_file():
            errors.append(f"missing GLB for {name}: {glb_path}")
            continue

        _clear_scene()
        bpy.ops.import_scene.gltf(filepath=str(glb_path))
        mesh_objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
        if not mesh_objs:
            errors.append(f"GLB import produced no mesh for {name}")
            continue

        if len(mesh_objs) > 1:
            bpy.ops.object.select_all(action="DESELECT")
            for o in mesh_objs:
                o.select_set(True)
            bpy.context.view_layer.objects.active = mesh_objs[0]
            bpy.ops.object.join()
        obj = mesh_objs[0]
        obj.name = f"{name}_visual"

        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

        # Verify Z-up bbox equivalence against Gate 1 STL / Bob eval
        bmin, bmax = _world_bbox(obj)
        ref_part = gate1.get("parts", {}).get(name, {})
        ref_topo = ref_part.get("topology", {})
        ref_min = ref_topo.get("bbox_min")
        ref_max = ref_topo.get("bbox_max")
        max_bbox_err_m = 0.0
        if ref_min and ref_max:
            errs = [abs(bmin[i] - ref_min[i]) for i in range(3)] + [abs(bmax[i] - ref_max[i]) for i in range(3)]
            max_bbox_err_m = max(errs)
            if max_bbox_err_m > 5e-4:
                errors.append(
                    f"{name}: glTF->Z-up bbox mismatch {max_bbox_err_m*1000:.3f} mm > 0.5 mm"
                )

        mat = _build_pbr_material(f"mat_{name}", mat_key)
        obj.data.materials.clear()
        obj.data.materials.append(mat)
        baked = _bake_pbr_textures(obj, mat, mat_key, tex_dir, name, args.tex_size, args.bake_samples)

        # Export Visual OBJ+MTL & USD
        vis_obj = vis_dir / f"{name}.obj"
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.ops.wm.obj_export(
            filepath=str(vis_obj),
            export_selected_objects=True,
            export_uv=True,
            export_normals=True,
            export_materials=True,
            path_mode="RELATIVE",
            forward_axis="Y",
            up_axis="Z",
        )

        vis_usd = vis_dir / f"{name}.usd"
        bpy.ops.wm.usd_export(
            filepath=str(vis_usd),
            selected_objects_only=True,
            export_materials=True,
            generate_preview_surface=True,
            export_textures=True,
            relative_paths=True,
        )

        # Create & export simplified Convex Hull Collision STL
        col_obj = _create_convex_collision(obj, f"{name}_col")
        col_stl = col_dir / f"{name}_col.stl"
        bpy.ops.object.select_all(action="DESELECT")
        col_obj.select_set(True)
        bpy.ops.wm.stl_export(filepath=str(col_stl), export_selected_objects=True)

        report_links[name] = {
            "material": mat_key,
            "visual_obj": str(vis_obj),
            "visual_usd": str(vis_usd),
            "collision_stl": str(col_stl),
            "visual_tris": len(obj.data.polygons),
            "collision_tris": len(col_obj.data.polygons),
            "max_bbox_err_mm": max_bbox_err_m * 1000.0,
            "baked_textures": baked,
        }

    report = {
        "ok": not errors,
        "errors": errors,
        "parts": report_links,
    }
    report_path = out_dir / "blender_export_report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
