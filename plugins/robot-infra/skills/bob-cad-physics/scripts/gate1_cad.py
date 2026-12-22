#!/usr/bin/env python3
"""Gate 1: Bob CAD eval, watertight STL topology audit, bbox tolerance & exact 3x3 inertials."""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from mesh_inertia import (  # noqa: E402
    MATERIAL_DENSITY,
    audit_mesh_topology,
    combine_inertial_with_components,
    compute_exact_mesh_inertia,
    load_stl_triangles,
    validate_inertia_tensor,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Gate 1: CAD watertight, bbox <= 0.5 mm, exact 3x3 inertials")
    parser.add_argument("--spec", required=True, help="Path to robot_spec.yaml")
    parser.add_argument("--pipes-dir", required=True, help="Directory with <part>.pipe files")
    parser.add_argument("--out-dir", required=True, help="Output directory for STL/GLB and reports")
    parser.add_argument("--bob-bin", default=None)
    parser.add_argument("--bbox-tol-m", type=float, default=5e-4, help="Default 0.5 mm")
    parser.add_argument("--vol-rel-tol", type=float, default=1e-3, help="Default 0.1%")
    args = parser.parse_args(argv)

    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    pipes_dir = Path(args.pipes_dir)
    out_dir = Path(args.out_dir)
    meshes_dir = out_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    bob_bin = args.bob_bin or shutil.which("bob") or "bob"

    parts = list(spec.get("links", [])) + list(spec.get("fixtures", []))
    errors: list[str] = []
    part_reports: dict[str, Any] = {}
    inertials_out: dict[str, Any] = {}

    for item in parts:
        name = item["name"]
        pipe_file = pipes_dir / item.get("pipe", f"{name}.pipe")
        if not pipe_file.is_file():
            errors.append(f"{name}: missing pipe file {pipe_file}")
            continue

        stl_path = meshes_dir / f"{name}.stl"
        glb_path = meshes_dir / f"{name}.glb"
        cmd = [bob_bin, "eval", "--full", "--out", str(stl_path), "--out", str(glb_path), str(pipe_file)]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            errors.append(f"{name}: bob eval failed ({proc.returncode}): {proc.stderr.strip()}")
            continue

        data = json.loads(proc.stdout)
        bob_warnings = data.get("warnings") or []
        if bob_warnings:
            errors.append(f"{name}: bob eval warnings: {bob_warnings}")

        bob_parts = data.get("parts") or {}
        if not bob_parts:
            errors.append(f"{name}: bob eval returned no parts")
            continue

        # Expect primary part matching link name or single part
        bob_info = bob_parts.get(name) or next(iter(bob_parts.values()))
        if bob_info.get("watertight") is not True:
            errors.append(f"{name}: bob reports watertight={bob_info.get('watertight')}")
        if int(bob_info.get("boundary_edges", 0)) != 0:
            errors.append(f"{name}: bob boundary_edges={bob_info.get('boundary_edges')}")
        if int(bob_info.get("non_manifold_edges", 0)) != 0:
            errors.append(f"{name}: bob non_manifold_edges={bob_info.get('non_manifold_edges')}")
        if int(bob_info.get("components", 1)) != 1:
            errors.append(f"{name}: bob components={bob_info.get('components')}")

        tris = load_stl_triangles(stl_path)
        topo = audit_mesh_topology(tris)
        if not topo["watertight"]:
            errors.append(
                f"{name}: STL not watertight (boundary={topo['boundary_edges']}, non_manifold={topo['non_manifold_edges']})"
            )
        if topo["shell_count"] != 1:
            errors.append(f"{name}: STL shell_count={topo['shell_count']} != 1")

        # Check bbox envelope tolerance vs spec
        expected_bbox = item.get("expected_bbox_size_m")
        bbox_err_m = 0.0
        if expected_bbox:
            errs = [abs(topo["bbox_size"][i] - float(expected_bbox[i])) for i in range(3)]
            bbox_err_m = max(errs)
            if bbox_err_m > args.bbox_tol_m:
                errors.append(
                    f"{name}: bbox size err {bbox_err_m*1000:.3f} mm > {args.bbox_tol_m*1000:.3f} mm "
                    f"(got {[round(x, 5) for x in topo['bbox_size']]}, exp {expected_bbox})"
                )

        # Check volume consistency between Bob eval and exported STL
        bob_vol = float(bob_info.get("volume", 0.0))
        stl_vol = abs(float(topo["signed_volume_m3"]))
        vol_rel_err = abs(stl_vol - bob_vol) / bob_vol if bob_vol > 0.0 else 0.0
        if bob_vol > 0.0 and vol_rel_err > args.vol_rel_tol:
            errors.append(f"{name}: STL/Bob volume rel err {vol_rel_err:.4e} > {args.vol_rel_tol:.4e}")

        mat_key = item.get("material", "al6061")
        rho = float(item.get("density_kg_m3", MATERIAL_DENSITY.get(mat_key, 2700.0)))
        base_ine = compute_exact_mesh_inertia(tris, rho)
        full_ine = combine_inertial_with_components(base_ine, item.get("concentrated_masses"))
        ine_errs = validate_inertia_tensor(full_ine["mass_kg"], full_ine["inertia_3x3"])
        errors.extend([f"{name}: {e}" for e in ine_errs])

        part_reports[name] = {
            "material": mat_key,
            "visual_material": item.get("visual_material") or mat_key,
            "density_kg_m3": rho,
            "bob_eval": bob_info,
            "topology": topo,
            "bbox_err_mm": bbox_err_m * 1000.0,
            "vol_rel_err": vol_rel_err,
            "inertial": full_ine,
            "stl_path": str(stl_path),
            "glb_path": str(glb_path),
        }
        inertials_out[name] = full_ine

    report = {
        "ok": not errors,
        "gate": "Gate 1 - CAD & Watertight",
        "errors": errors,
        "parts": part_reports,
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "gate1_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (out_dir / "inertials.json").write_text(
        json.dumps({"inertials": inertials_out}, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps({"ok": report["ok"], "errors": errors, "parts_checked": len(part_reports)}, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
