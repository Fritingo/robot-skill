#!/usr/bin/env python3
"""FDM Printability, Watertight Manifold, Cavity Probe & ManipulationAssetBundle Gate.

Python 3.10+ standard library only (zero third-party imports).
"""

from __future__ import annotations

import argparse
import json
import math
import re
import struct
import sys
from collections import Counter
from pathlib import Path
from typing import Any

Vec3 = tuple[float, float, float]
Tri = tuple[Vec3, Vec3, Vec3]

SNAKE_CASE_RE = re.compile(r"^[a-z][a-z0-9_]*$")
REQUIRED_BUNDLE_FIELDS = (
    "schema_version",
    "asset_name",
    "units",
    "mass_kg",
    "print_bed_pose",
    "operational_pose",
    "visual_mesh",
    "collision_meshes",
    "grasp_sites",
    "functional_tip_sites",
    "clearance_roles",
)


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def _dist(a: Vec3, b: Vec3) -> float:
    return _norm(_sub(a, b))


def load_stl(path: Path) -> list[Tri]:
    """Load binary or ASCII STL into a list of triangles."""
    data = path.read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        expected_len = 84 + tri_count * 50
        if expected_len == len(data):
            tris: list[Tri] = []
            offset = 84
            for _ in range(tri_count):
                vals = struct.unpack_from("<12fH", data, offset)
                v0 = (vals[3], vals[4], vals[5])
                v1 = (vals[6], vals[7], vals[8])
                v2 = (vals[9], vals[10], vals[11])
                tris.append((v0, v1, v2))
                offset += 50
            return tris

    # Fallback to ASCII STL
    text = data.decode("utf-8", errors="replace")
    verts: list[Vec3] = []
    tris = []
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            if len(verts) == 3:
                tris.append((verts[0], verts[1], verts[2]))
                verts.clear()
    if not tris:
        raise ValueError(f"No valid triangles parsed from STL: {path}")
    return tris


def _qkey(v: Vec3, digits: int = 6) -> tuple[float, float, float]:
    return (round(v[0], digits), round(v[1], digits), round(v[2], digits))


def point_to_triangle_distance(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> float:
    """Exact 3D point-to-triangle distance (Ericson Voronoi regions)."""
    ab = _sub(b, a)
    ac = _sub(c, a)
    ap = _sub(p, a)
    d1 = _dot(ab, ap)
    d2 = _dot(ac, ap)
    if d1 <= 0.0 and d2 <= 0.0:
        return _dist(p, a)

    bp = _sub(p, b)
    d3 = _dot(ab, bp)
    d4 = _dot(ac, bp)
    if d3 >= 0.0 and d4 <= d3:
        return _dist(p, b)

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        v = d1 / (d1 - d3)
        return _dist(p, _add(a, _scale(ab, v)))

    cp = _sub(p, c)
    d5 = _dot(ab, cp)
    d6 = _dot(ac, cp)
    if d6 >= 0.0 and d5 <= d6:
        return _dist(p, c)

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        w = d2 / (d2 - d6)
        return _dist(p, _add(a, _scale(ac, w)))

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return _dist(p, _add(b, _scale(_sub(c, b), w)))

    denom = 1.0 / (va + vb + vc)
    v = vb * denom
    w = vc * denom
    closest = _add(a, _add(_scale(ab, v), _scale(ac, w)))
    return _dist(p, closest)


def analyze_mesh(
    tris: list[Tri],
    bed_mm: tuple[float, float, float],
    max_overhang_deg: float,
    strict_codesign: bool,
    cavity_probes: list[tuple[float, float, float, float]],
    z_tol_mm: float = 0.05,
    units: str = "mm",
) -> dict[str, Any]:
    """Compute watertight, FDM printability, concavity, and cavity probe metrics."""
    if units == "m":
        tris = [(_scale(v0, 1000.0), _scale(v1, 1000.0), _scale(v2, 1000.0)) for v0, v1, v2 in tris]
    edge_counts: Counter[tuple[tuple[float, float, float], tuple[float, float, float]]] = Counter()
    signed_vol = 0.0
    total_area = 0.0
    bed_contact_area = 0.0
    overhang_area = 0.0
    above_bed_area = 0.0

    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    for v0, v1, v2 in tris:
        for v in (v0, v1, v2):
            xs.append(v[0])
            ys.append(v[1])
            zs.append(v[2])
        k0, k1, k2 = _qkey(v0), _qkey(v1), _qkey(v2)
        for ka, kb in ((k0, k1), (k1, k2), (k2, k0)):
            edge = (ka, kb) if ka <= kb else (kb, ka)
            edge_counts[edge] += 1
        signed_vol += _dot(v0, _cross(v1, v2)) / 6.0

    z_min, z_max = min(zs), max(zs)
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    dx, dy, dz = x_max - x_min, y_max - y_min, z_max - z_min
    bbox_vol = max(dx * dy * dz, 1e-12)

    overhang_nz_thresh = -math.sin(math.radians(max_overhang_deg))
    for v0, v1, v2 in tris:
        n_vec = _cross(_sub(v1, v0), _sub(v2, v0))
        n_len = _norm(n_vec)
        if n_len <= 1e-12:
            continue
        area = 0.5 * n_len
        nz = n_vec[2] / n_len
        total_area += area
        on_bed = all(v[2] <= z_min + z_tol_mm for v in (v0, v1, v2))
        if on_bed and nz < -0.5:
            bed_contact_area += area
        elif not on_bed:
            above_bed_area += area
            if nz < overhang_nz_thresh:
                overhang_area += area

    boundary_edges = sum(1 for c in edge_counts.values() if c == 1)
    non_manifold_edges = sum(1 for c in edge_counts.values() if c > 2)
    watertight = boundary_edges == 0 and non_manifold_edges == 0 and signed_vol > 0.0

    bx, by, bz = bed_mm
    fits_bed = ((dx <= bx and dy <= by) or (dy <= bx and dx <= by)) and dz <= bz

    min_bed_area = 50.0 if strict_codesign else 25.0
    max_overhang_pct = 3.5 if strict_codesign else 5.0
    overhang_ratio_pct = (overhang_area / total_area * 100.0) if total_area > 0 else 0.0
    concavity_ratio = max(0.0, (bbox_vol - max(signed_vol, 0.0)) / bbox_vol)
    needs_convex_decomp = concavity_ratio > 0.10

    probe_results: list[dict[str, Any]] = []
    probes_ok = True
    for px, py, pz, r in cavity_probes:
        p: Vec3 = (px, py, pz)
        min_d = min(point_to_triangle_distance(p, v0, v1, v2) for v0, v1, v2 in tris)
        passed = min_d >= r
        if not passed:
            probes_ok = False
        probe_results.append(
            {
                "center_mm": [px, py, pz],
                "radius_mm": r,
                "min_dist_mm": round(min_d, 6),
                "passed": passed,
            }
        )

    failures: list[str] = []
    if not watertight:
        failures.append(
            f"Not watertight manifold (boundary={boundary_edges}, "
            f"non_manifold={non_manifold_edges}, signed_vol_mm3={signed_vol:.3f})"
        )
    if not fits_bed:
        failures.append(
            f"Exceeds bed {bx}x{by}x{bz} mm (dims={dx:.2f}x{dy:.2f}x{dz:.2f} mm)"
        )
    if bed_contact_area < min_bed_area:
        failures.append(
            f"Bed contact area {bed_contact_area:.2f} mm^2 < {min_bed_area:.2f} mm^2"
        )
    if overhang_ratio_pct > max_overhang_pct:
        failures.append(
            f"Unsupported overhang {overhang_ratio_pct:.2f}% > {max_overhang_pct:.2f}%"
        )
    if not probes_ok:
        failures.append("One or more cavity probes failed min_dist_mm >= r_mm")

    return {
        "triangles": len(tris),
        "bbox_mm": {"dx": round(dx, 4), "dy": round(dy, 4), "dz": round(dz, 4), "z_min": round(z_min, 4)},
        "watertight": watertight,
        "boundary_edges": boundary_edges,
        "non_manifold_edges": non_manifold_edges,
        "signed_volume_mm3": round(signed_vol, 4),
        "surface_area_mm2": round(total_area, 4),
        "bed_mm": [bx, by, bz],
        "fits_bed": fits_bed,
        "bed_contact_area_mm2": round(bed_contact_area, 4),
        "min_bed_contact_area_mm2": min_bed_area,
        "max_overhang_deg": max_overhang_deg,
        "overhang_area_mm2": round(overhang_area, 4),
        "above_bed_area_mm2": round(above_bed_area, 4),
        "overhang_ratio_pct": round(overhang_ratio_pct, 4),
        "max_overhang_ratio_pct": max_overhang_pct,
        "concavity_ratio": round(concavity_ratio, 4),
        "requires_convex_decomposition": needs_convex_decomp,
        "cavity_probes": probe_results,
        "strict_codesign": strict_codesign,
        "passed": len(failures) == 0,
        "failures": failures,
    }


def validate_bundle(bundle: dict[str, Any]) -> list[str]:
    """Validate ManipulationAssetBundle schema v1.0."""
    errors: list[str] = []
    for field in REQUIRED_BUNDLE_FIELDS:
        if field not in bundle:
            errors.append(f"Missing required field: {field}")

    if bundle.get("schema_version") != "1.0":
        errors.append("schema_version must be '1.0'")

    asset_name = bundle.get("asset_name")
    if not isinstance(asset_name, str) or not SNAKE_CASE_RE.match(asset_name):
        errors.append(f"asset_name must be snake_case, got {asset_name!r}")

    units = bundle.get("units")
    if not isinstance(units, dict) or units.get("length") not in ("mm", "m"):
        errors.append("units.length must be 'mm' or 'm'")

    mass_kg = bundle.get("mass_kg")
    if not isinstance(mass_kg, (int, float)) or mass_kg <= 0:
        errors.append("mass_kg must be > 0")

    collision_meshes = bundle.get("collision_meshes")
    if not isinstance(collision_meshes, list) or len(collision_meshes) == 0:
        errors.append("collision_meshes must be a non-empty list")

    for site_field in ("grasp_sites", "functional_tip_sites", "clearance_roles"):
        if site_field in bundle and not isinstance(bundle[site_field], (list, dict)):
            errors.append(f"{site_field} must be a list or dict")

    return errors


def emit_bundle(out_path: Path, stl_path: Path, asset_name: str, mass_kg: float, units: str) -> dict[str, Any]:
    """Emit a typed ManipulationAssetBundle v1.0 JSON file."""
    bundle: dict[str, Any] = {
        "schema_version": "1.0",
        "asset_name": asset_name,
        "units": {"length": units, "mass": "kg"},
        "mass_kg": mass_kg,
        "print_bed_pose": {"xyz": [0.0, 0.0, 0.0], "rpy_rad": [0.0, 0.0, 0.0]},
        "operational_pose": {"xyz": [0.0, 0.0, 0.0], "rpy_rad": [0.0, 0.0, 0.0]},
        "visual_mesh": str(stl_path.name),
        "collision_meshes": [str(stl_path.name)],
        "grasp_sites": [],
        "functional_tip_sites": [],
        "clearance_roles": {"self": "default"},
    }
    errors = validate_bundle(bundle)
    if errors:
        raise ValueError("Invalid emitted bundle: " + "; ".join(errors))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(bundle, indent=2) + "\n", encoding="utf-8")
    return bundle


def _parse_floats(raw: str, count: int, name: str) -> tuple[float, ...]:
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != count:
        raise ValueError(f"{name} expects {count} comma-separated floats, got {raw!r}")
    return tuple(float(p) for p in parts)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="FDM Printability & ManipulationAssetBundle Gate")
    parser.add_argument("stl", nargs="?", type=Path, help="Input STL file (binary or ASCII)")
    parser.add_argument("--bed-mm", default="220,220,220", help="Build volume X,Y,Z in mm (default: 220,220,220)")
    parser.add_argument("--max-overhang-deg", type=float, default=45.0, help="Max unsupported overhang angle (deg)")
    parser.add_argument("--strict-codesign", action="store_true", help="Tighten bed area >=50 mm^2 and overhang <=3.5%")
    parser.add_argument(
        "--verify-cavity-probe-mm",
        action="append",
        default=[],
        help="Repeatable sphere probe x,y,z,r in mm (use = syntax for negative coords)",
    )
    parser.add_argument("--emit-bundle", type=Path, help="Write ManipulationAssetBundle v1.0 JSON to this path")
    parser.add_argument("--asset-name", default="unnamed_asset", help="snake_case asset_name for --emit-bundle")
    parser.add_argument("--mass-kg", type=float, default=0.1, help="Positive mass_kg for --emit-bundle")
    parser.add_argument("--units", choices=("mm", "m"), default="mm", help="Input STL length units and --emit-bundle units (default: mm)")
    parser.add_argument("--validate-bundle", type=Path, help="Validate an existing bundle.json")
    args = parser.parse_args(argv)

    if args.validate_bundle:
        data = json.loads(args.validate_bundle.read_text(encoding="utf-8"))
        errors = validate_bundle(data)
        print(json.dumps({"bundle": str(args.validate_bundle), "valid": len(errors) == 0, "errors": errors}, indent=2))
        return 0 if not errors else 1

    if not args.stl:
        parser.error("Provide an input STL file or --validate-bundle")

    bed_mm = _parse_floats(args.bed_mm, 3, "--bed-mm")
    probes = [_parse_floats(p, 4, "--verify-cavity-probe-mm") for p in args.verify_cavity_probe_mm]
    tris = load_stl(args.stl)
    report = analyze_mesh(
        tris=tris,
        bed_mm=(bed_mm[0], bed_mm[1], bed_mm[2]),
        max_overhang_deg=args.max_overhang_deg,
        strict_codesign=args.strict_codesign,
        cavity_probes=[(p[0], p[1], p[2], p[3]) for p in probes],
        units=args.units,
    )

    if args.emit_bundle:
        emit_bundle(args.emit_bundle, args.stl, args.asset_name, args.mass_kg, args.units)
        report["bundle_emitted"] = str(args.emit_bundle)

    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
