#!/usr/bin/env python3
"""Headless Blender script: build a 2-DOF robot arm in meters (Z-up) with
COL_Visual + simplified COL_Collision proxies and export USD.

Usage:
  blender --background --python build_2dof_arm_usd.py -- --out /tmp/two_dof_arm.usd
"""
from __future__ import annotations

import argparse
import os
import sys

import bpy


def parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(description="Build 2-DOF arm USD in Blender.")
    ap.add_argument("--out", default=os.environ.get("BLENDER_USD_OUT", "/tmp/two_dof_arm.usd"))
    ap.add_argument("--l1", type=float, default=float(os.environ.get("ARM_L1", "0.4")))
    ap.add_argument("--l2", type=float, default=float(os.environ.get("ARM_L2", "0.35")))
    return ap.parse_args(argv)


def get_or_create_collection(name: str, parent: bpy.types.Collection) -> bpy.types.Collection:
    col = bpy.data.collections.get(name)
    if col is None:
        col = bpy.data.collections.new(name)
        parent.children.link(col)
    return col


def move_to_collection(obj: bpy.types.Object, target: bpy.types.Collection) -> None:
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    target.objects.link(obj)


def make_material(name: str, rgba: tuple[float, float, float, float]) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = 0.4
        bsdf.inputs["Metallic"].default_value = 0.2
    return mat


def add_cylinder_link(
    name: str,
    radius: float,
    depth: float,
    loc: tuple[float, float, float],
    col_visual: bpy.types.Collection,
    col_collision: bpy.types.Collection,
    mat: bpy.types.Material,
    parent: bpy.types.Object | None = None,
) -> bpy.types.Object:
    bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=radius, depth=depth, location=loc)
    vis = bpy.context.active_object
    vis.name = name
    vis.data.materials.append(mat)
    if parent is not None:
        vis.parent = parent
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    move_to_collection(vis, col_visual)

    # Simplified convex collision proxy (8-sided cylinder) aligned to visual link
    bpy.ops.mesh.primitive_cylinder_add(vertices=8, radius=radius * 0.98, depth=depth * 0.98, location=loc)
    col = bpy.context.active_object
    col.name = f"{name}_col"
    col.parent = vis
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    move_to_collection(col, col_collision)
    return vis


def main() -> None:
    args = parse_args()
    bpy.ops.wm.read_factory_settings(use_empty=True)

    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    col_visual = get_or_create_collection("COL_Visual", scene.collection)
    col_collision = get_or_create_collection("COL_Collision", scene.collection)

    mat_base = make_material("MAT_Base", (0.15, 0.18, 0.22, 1.0))
    mat_link1 = make_material("MAT_Link1", (0.85, 0.35, 0.10, 1.0))
    mat_link2 = make_material("MAT_Link2", (0.20, 0.55, 0.85, 1.0))

    base = add_cylinder_link("base_link", 0.08, 0.10, (0.0, 0.0, 0.05), col_visual, col_collision, mat_base)
    link1 = add_cylinder_link(
        "link_1", 0.04, args.l1, (0.0, 0.0, 0.10 + args.l1 / 2.0), col_visual, col_collision, mat_link1, parent=base
    )
    add_cylinder_link(
        "link_2", 0.03, args.l2, (0.0, 0.0, args.l1 / 2.0 + args.l2 / 2.0), col_visual, col_collision, mat_link2, parent=link1
    )

    out_path = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    bpy.ops.wm.usd_export(filepath=out_path, export_materials=True, selected_objects_only=False)
    print(f"Exported 2-DOF arm USD to {out_path}")


if __name__ == "__main__":
    main()
