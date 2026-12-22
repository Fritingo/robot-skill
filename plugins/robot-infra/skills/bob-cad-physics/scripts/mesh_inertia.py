#!/usr/bin/env python3
"""Exact watertight STL topology audit & 3x3 inertia tensor calculator.

Uses Python 3.10+ stdlib + numpy only (zero trimesh dependency).
Computes exact signed volume, center of mass, and full 3x3 inertia tensor
via the tetrahedral divergence theorem, plus composite parallel-axis
addition for concentrated motor/harmonic-drive masses.
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np

MATERIAL_DENSITY: dict[str, float] = {
    "al6061": 2700.0,
    "aluminum": 2700.0,
    "ss304": 7930.0,
    "steel": 7850.0,
    "cfrp": 1600.0,
    "brass": 8500.0,
    "titanium": 4430.0,
    "abs": 1040.0,
}


def load_stl_triangles(path: str | Path) -> np.ndarray:
    """Load binary or ASCII STL into shape (N, 3, 3) float64 array."""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + tri_count * 50:
            raw = np.frombuffer(data, dtype=np.uint8, offset=84).reshape(tri_count, 50)
            verts = raw[:, 12:48].copy().view("<f4").reshape(tri_count, 3, 3)
            return verts.astype(np.float64)

    text = data.decode("utf-8", errors="ignore")
    tris: list[list[list[float]]] = []
    cur: list[list[float]] = []
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            if len(parts) >= 4:
                cur.append([float(parts[1]), float(parts[2]), float(parts[3])])
                if len(cur) == 3:
                    tris.append(cur)
                    cur = []
    if not tris:
        raise ValueError(f"No triangles found in STL: {path}")
    return np.asarray(tris, dtype=np.float64)


def _quantize_vertex(v: np.ndarray, scale: float = 1e7) -> tuple[int, int, int]:
    return (int(round(float(v[0]) * scale)), int(round(float(v[1]) * scale)), int(round(float(v[2]) * scale)))


def audit_mesh_topology(triangles: np.ndarray, quant_scale: float = 1e7) -> dict[str, Any]:
    """Audit closedness, boundary/non-manifold edges, shell count, and bbox."""
    n = int(triangles.shape[0])
    if n == 0:
        return {
            "triangles": 0,
            "watertight": False,
            "boundary_edges": 0,
            "non_manifold_edges": 0,
            "shell_count": 0,
            "signed_volume_m3": 0.0,
            "bbox_min": [0.0, 0.0, 0.0],
            "bbox_max": [0.0, 0.0, 0.0],
            "bbox_size": [0.0, 0.0, 0.0],
        }

    v0 = triangles[:, 0, :]
    v1 = triangles[:, 1, :]
    v2 = triangles[:, 2, :]
    signed_vol = float(np.sum(np.einsum("ij,ij->i", v0, np.cross(v1, v2))) / 6.0)

    pts = triangles.reshape(-1, 3)
    bmin = pts.min(axis=0)
    bmax = pts.max(axis=0)
    bsize = bmax - bmin

    undirected_faces: dict[tuple[tuple[int, int, int], tuple[int, int, int]], list[int]] = defaultdict(list)
    directed_count: dict[tuple[tuple[int, int, int], tuple[int, int, int]], int] = defaultdict(int)

    for fi in range(n):
        q0 = _quantize_vertex(triangles[fi, 0], quant_scale)
        q1 = _quantize_vertex(triangles[fi, 1], quant_scale)
        q2 = _quantize_vertex(triangles[fi, 2], quant_scale)
        for a, b in ((q0, q1), (q1, q2), (q2, q0)):
            if a == b:
                continue
            key = (a, b) if a < b else (b, a)
            undirected_faces[key].append(fi)
            directed_count[(a, b)] += 1

    boundary_edges = 0
    non_manifold_edges = 0
    adj: dict[int, list[int]] = defaultdict(list)
    for (a, b), flist in undirected_faces.items():
        if len(flist) < 2:
            boundary_edges += 1
        elif len(flist) > 2:
            non_manifold_edges += 1
        else:
            # Check consistent orientation: opposite directed edges
            if directed_count[(a, b)] != 1 or directed_count[(b, a)] != 1:
                non_manifold_edges += 1
            f_a, f_b = flist
            adj[f_a].append(f_b)
            adj[f_b].append(f_a)

    visited = [False] * n
    shells = 0
    for i in range(n):
        if visited[i]:
            continue
        shells += 1
        stack = [i]
        visited[i] = True
        while stack:
            cur = stack.pop()
            for nb in adj.get(cur, ()):
                if not visited[nb]:
                    visited[nb] = True
                    stack.append(nb)

    watertight = (boundary_edges == 0) and (non_manifold_edges == 0) and (signed_vol > 0.0)
    return {
        "triangles": n,
        "watertight": bool(watertight),
        "boundary_edges": int(boundary_edges),
        "non_manifold_edges": int(non_manifold_edges),
        "shell_count": int(shells),
        "signed_volume_m3": signed_vol,
        "bbox_min": [float(x) for x in bmin],
        "bbox_max": [float(x) for x in bmax],
        "bbox_size": [float(x) for x in bsize],
    }


def compute_exact_mesh_inertia(triangles: np.ndarray, density_kg_m3: float) -> dict[str, Any]:
    """Compute exact volume, CoM, and 3x3 inertia tensor about CoM via tetrahedra."""
    if density_kg_m3 <= 0.0:
        raise ValueError(f"density_kg_m3 must be > 0, got {density_kg_m3}")
    v0 = triangles[:, 0, :]
    v1 = triangles[:, 1, :]
    v2 = triangles[:, 2, :]

    det = np.einsum("ij,ij->i", v0, np.cross(v1, v2))
    vol_signed = float(np.sum(det) / 6.0)
    flip = -1.0 if vol_signed < 0.0 else 1.0
    det = det * flip
    vol = abs(vol_signed)
    if vol <= 0.0:
        raise ValueError("Mesh has zero enclosed volume")

    # Exact center of mass
    com = np.sum(((v0 + v1 + v2) / 4.0) * (det[:, None] / 6.0), axis=0) / vol

    # Exact covariance matrix C_ij = int_V x_i x_j dV about origin
    # For simplex (0, v0, v1, v2): (det/120) * (2*(v0v0^T + v1v1^T + v2v2^T) + cross terms)
    vsum = v0 + v1 + v2
    cov_origin = np.zeros((3, 3), dtype=np.float64)
    for i in range(3):
        for j in range(i, 3):
            term = (
                vsum[:, i] * vsum[:, j]
                + v0[:, i] * v0[:, j]
                + v1[:, i] * v1[:, j]
                + v2[:, i] * v2[:, j]
            )
            val = float(np.sum(det * term) / 120.0)
            cov_origin[i, j] = val
            cov_origin[j, i] = val

    # Shift covariance to CoM: C_com = C_origin - V * (c c^T)
    cov_com = cov_origin - vol * np.outer(com, com)
    trace_com = float(np.trace(cov_com))
    i_com = density_kg_m3 * (trace_com * np.eye(3) - cov_com)
    i_com = 0.5 * (i_com + i_com.T)
    mass = float(density_kg_m3 * vol)

    return {
        "density_kg_m3": float(density_kg_m3),
        "volume_m3": float(vol),
        "mass_kg": mass,
        "com_m": [float(x) for x in com],
        "inertia_3x3": [[float(i_com[r, c]) for c in range(3)] for r in range(3)],
        "ixx": float(i_com[0, 0]),
        "iyy": float(i_com[1, 1]),
        "izz": float(i_com[2, 2]),
        "ixy": float(i_com[0, 1]),
        "ixz": float(i_com[0, 2]),
        "iyz": float(i_com[1, 2]),
    }


def _primitive_inertia_com(mass: float, shape: str, dims: list[float]) -> np.ndarray:
    shape = shape.lower()
    if shape == "cylinder":
        # dims = [radius, height] with axis along Z
        r, h = float(dims[0]), float(dims[1])
        ixx = mass * (3.0 * r * r + h * h) / 12.0
        izz = 0.5 * mass * r * r
        return np.diag([ixx, ixx, izz])
    if shape == "box":
        # dims = [sx, sy, sz]
        sx, sy, sz = float(dims[0]), float(dims[1]), float(dims[2])
        return np.diag([
            mass * (sy * sy + sz * sz) / 12.0,
            mass * (sx * sx + sz * sz) / 12.0,
            mass * (sx * sx + sy * sy) / 12.0,
        ])
    if shape == "sphere":
        r = float(dims[0])
        val = 0.4 * mass * r * r
        return np.diag([val, val, val])
    raise ValueError(f"Unsupported concentrated mass shape: {shape}")


def combine_inertial_with_components(
    base_inertial: dict[str, Any],
    components: list[dict[str, Any]] | None,
) -> dict[str, Any]:
    """Combine base mesh inertial with concentrated motor/reducer masses."""
    if not components:
        return dict(base_inertial)

    total_m = float(base_inertial["mass_kg"])
    base_c = np.asarray(base_inertial["com_m"], dtype=np.float64)
    weighted_c = total_m * base_c
    items: list[tuple[float, np.ndarray, np.ndarray]] = [
        (total_m, base_c, np.asarray(base_inertial["inertia_3x3"], dtype=np.float64))
    ]
    for comp in components:
        cm = float(comp["mass_kg"])
        cc = np.asarray(comp["com_m"], dtype=np.float64)
        ci = _primitive_inertia_com(cm, comp.get("shape", "cylinder"), comp.get("dims", [0.03, 0.04]))
        items.append((cm, cc, ci))
        total_m += cm
        weighted_c += cm * cc

    new_c = weighted_c / total_m
    new_i = np.zeros((3, 3), dtype=np.float64)
    for cm, cc, ci in items:
        d = cc - new_c
        shift = cm * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))
        new_i += ci + shift
    new_i = 0.5 * (new_i + new_i.T)

    out = dict(base_inertial)
    out.update({
        "mass_kg": float(total_m),
        "com_m": [float(x) for x in new_c],
        "inertia_3x3": [[float(new_i[r, c]) for c in range(3)] for r in range(3)],
        "ixx": float(new_i[0, 0]),
        "iyy": float(new_i[1, 1]),
        "izz": float(new_i[2, 2]),
        "ixy": float(new_i[0, 1]),
        "ixz": float(new_i[0, 2]),
        "iyz": float(new_i[1, 2]),
        "concentrated_components": len(components),
    })
    return out


def validate_inertia_tensor(mass_kg: float, inertia_3x3: Any, tol: float = 1e-12) -> list[str]:
    """Verify mass > 0, symmetry, positive-definiteness, and triangle inequalities."""
    errors: list[str] = []
    if mass_kg <= 0.0 or not math.isfinite(mass_kg):
        errors.append(f"invalid mass_kg: {mass_kg}")
        return errors
    mat = np.asarray(inertia_3x3, dtype=np.float64)
    if mat.shape != (3, 3) or not np.all(np.isfinite(mat)):
        errors.append("inertia tensor must be finite 3x3")
        return errors
    asym = float(np.max(np.abs(mat - mat.T)))
    if asym > tol:
        errors.append(f"inertia tensor not symmetric (max asymmetry {asym:.3e})")
    eigvals = np.linalg.eigvalsh(0.5 * (mat + mat.T))
    if np.any(eigvals <= 0.0):
        errors.append(f"inertia tensor not positive-definite (eigvals={eigvals.tolist()})")
        return errors
    i1, i2, i3 = float(eigvals[0]), float(eigvals[1]), float(eigvals[2])
    if not (i1 + i2 > i3 and i2 + i3 > i1 and i3 + i1 > i2):
        errors.append(
            f"inertia principal moments violate triangle inequality: ({i1:.3e}, {i2:.3e}, {i3:.3e})"
        )
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Exact watertight STL topology & 3x3 inertia tool")
    parser.add_argument("--stl", required=True, help="Path to STL mesh file")
    parser.add_argument("--material", choices=sorted(MATERIAL_DENSITY), default="al6061")
    parser.add_argument("--density", type=float, default=None, help="Override density kg/m^3")
    parser.add_argument("--out", default=None, help="Optional JSON output path")
    args = parser.parse_args(argv)

    rho = args.density if args.density is not None else MATERIAL_DENSITY[args.material]
    tris = load_stl_triangles(args.stl)
    topo = audit_mesh_topology(tris)
    inertial = compute_exact_mesh_inertia(tris, rho)
    errors = validate_inertia_tensor(inertial["mass_kg"], inertial["inertia_3x3"])
    if not topo["watertight"]:
        errors.append(
            f"mesh not watertight (boundary={topo['boundary_edges']}, non_manifold={topo['non_manifold_edges']})"
        )

    result = {
        "ok": not errors,
        "stl": str(args.stl),
        "material": args.material,
        "topology": topo,
        "inertial": inertial,
        "errors": errors,
    }
    text = json.dumps(result, indent=2)
    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
