#!/usr/bin/env python3
"""Headless Blender script: build a 2-DOF robot arm in meters (Z-up) and export USD.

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


def make_material(name: str, rgba: tuple[float, float, float, float]) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = 0.4
    return mat


def add_cylinder_link(name: str, radius: float, depth: float, loc: tuple[float, float, float],
                      mat: bpy.types.Material, parent: bpy.types.Object | None = None) -> bpy.types.Object:
    bpy.ops.mesh.primitive_cylinder_add(radius=radius, depth=depth, location=loc)
    obj = bpy.context.active_object
    obj.name = name
    obj.data.materials.append(mat)
    if parent is not None:
        obj.parent = parent
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    return obj


def main() -> None:
    args = parse_args()
    bpy.ops.wm.read_factory_settings(use_empty=True)

    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    mat_base = make_material("mat_base", (0.15, 0.18, 0.22, 1.0))
    mat_link1 = make_material("mat_link1", (0.85, 0.35, 0.10, 1.0))
    mat_link2 = make_material("mat_link2", (0.20, 0.55, 0.85, 1.0))

    base = add_cylinder_link("base_link", 0.08, 0.10, (0.0, 0.0, 0.05), mat_base)
    link1 = add_cylinder_link("link_1", 0.04, args.l1, (0.0, 0.0, 0.10 + args.l1 / 2.0), mat_link1, parent=base)
    add_cylinder_link("link_2", 0.03, args.l2, (0.0, 0.0, args.l1 / 2.0 + args.l2 / 2.0), mat_link2, parent=link1)

    out_path = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    bpy.ops.wm.usd_export(filepath=out_path, export_materials=True, selected_objects_only=False)
    print(f"Exported 2-DOF arm USD to {out_path}")


if __name__ == "__main__":
    main()
