#!/usr/bin/env python3
"""Bob CAD-to-Physics QA Gate (Python 3.10+ stdlib only, zero hardcoded user paths).

Mode 1 (--pipe): runs `bob eval --json FILE.pipe` and checks watertight, warnings,
  components == 1, expected genus, vertical bbox contact, and computes mass/inertia.
Mode 2 (--check-kinematics): validates per-timestep FK(q) link attachment,
  nut-to-socket seating, helical pitch law, coaxial error, and ground clearance.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

MATERIAL_DENSITY: dict[str, float] = {
    "steel": 7850.0,
    "brass": 8500.0,
    "aluminum": 2700.0,
    "abs": 1040.0,
}

DEFAULT_CONTACT_TOL = 1e-3
LINK_DETACH_TOL = 1e-4
SEATING_TOL = 1e-3
PITCH_TOL = 1e-3
COAXIAL_TOL = 1e-3


def _parse_bbox(info: object) -> tuple[list[float], list[float]] | None:
    if isinstance(info, dict):
        if "bbox_min" in info and "bbox_max" in info:
            return [float(x) for x in info["bbox_min"]], [float(x) for x in info["bbox_max"]]
        if "min" in info and "max" in info:
            return [float(x) for x in info["min"]], [float(x) for x in info["max"]]
        if "bbox" in info:
            return _parse_bbox(info["bbox"])
    if isinstance(info, (list, tuple)) and len(info) == 2:
        return [float(x) for x in info[0]], [float(x) for x in info[1]]
    return None


def _extract_parts(data: dict) -> dict[str, dict]:
    parts = data.get("parts")
    if isinstance(parts, dict):
        return parts
    if isinstance(parts, list):
        return {str(p.get("name", f"part_{i}")): p for i, p in enumerate(parts) if isinstance(p, dict)}
    return {}


def compute_inertials(parts: dict[str, dict], material: str) -> dict[str, dict]:
    rho = MATERIAL_DENSITY[material]
    out: dict[str, dict] = {}
    for name, info in parts.items():
        vol = float(info.get("volume", 0.0))
        mass = rho * vol
        parsed = _parse_bbox(info)
        if parsed is not None:
            bmin, bmax = parsed
            dx = abs(bmax[0] - bmin[0])
            dy = abs(bmax[1] - bmin[1])
            dz = abs(bmax[2] - bmin[2])
        else:
            dx = dy = dz = 0.0
        out[name] = {
            "material": material,
            "density": rho,
            "volume_m3": vol,
            "mass_kg": mass,
            "ixx": mass * (dy * dy + dz * dz) / 12.0,
            "iyy": mass * (dx * dx + dz * dz) / 12.0,
            "izz": mass * (dx * dx + dy * dy) / 12.0,
        }
    return out


def validate_bob_eval(
    data: dict,
    *,
    expect_genus: dict[str, int] | None = None,
    contacts: list[tuple[str, str, float]] | None = None,
) -> list[str]:
    errors: list[str] = []
    warnings = data.get("warnings") or []
    if warnings:
        errors.append(f"bob eval warnings non-empty: {warnings}")

    parts = _extract_parts(data)
    if not parts:
        errors.append("bob eval returned no parts")
        return errors

    for name, info in parts.items():
        if info.get("watertight") is not True:
            errors.append(f"{name}: not watertight ({info.get('watertight')})")
        comps = int(info.get("components", 1))
        if comps != 1:
            errors.append(f"{name}: expected components == 1, got {comps}")
        p_warnings = info.get("warnings") or []
        if p_warnings:
            errors.append(f"{name}: part warnings non-empty: {p_warnings}")
        if expect_genus and name in expect_genus:
            actual = int(info.get("genus", 0))
            if actual != expect_genus[name]:
                errors.append(f"{name}: expected genus == {expect_genus[name]}, got {actual}")

    for top_name, sup_name, tol in contacts or []:
        if top_name not in parts or sup_name not in parts:
            errors.append(f"contact check missing part(s): {top_name}, {sup_name}")
            continue
        top_bb = _parse_bbox(parts[top_name])
        sup_bb = _parse_bbox(parts[sup_name])
        if top_bb is None or sup_bb is None:
            errors.append(f"contact check missing bbox for {top_name}:{sup_name}")
            continue
        gap = abs(top_bb[0][2] - sup_bb[1][2])
        if gap > tol:
            errors.append(f"contact {top_name}:{sup_name} vertical gap {gap:.6f} m > tol {tol:.6f} m")

    return errors


def validate_kinematics(data: dict) -> list[str]:
    errors: list[str] = []
    steps = data.get("timesteps")
    if not isinstance(steps, list) or not steps:
        return ["kinematics JSON must contain a non-empty 'timesteps' list"]

    for idx, step in enumerate(steps):
        t = step.get("t", idx)
        if "link_detach_m" in step and float(step["link_detach_m"]) >= LINK_DETACH_TOL:
            errors.append(
                f"t={t}: link detachment {float(step['link_detach_m']):.6f} m >= {LINK_DETACH_TOL} m"
            )
        if step.get("grasped") and "nut_socket_error_m" in step:
            err = float(step["nut_socket_error_m"])
            if err >= SEATING_TOL:
                errors.append(f"t={t}: nut-to-socket seating error {err:.6f} m >= {SEATING_TOL} m")
        if all(k in step for k in ("z", "z0", "pitch", "theta_rad")):
            z = float(step["z"])
            z0 = float(step["z0"])
            pitch = float(step["pitch"])
            theta = float(step["theta_rad"])
            helical_err = abs((z - z0) + pitch * (theta / (2.0 * math.pi)))
            if helical_err >= PITCH_TOL:
                errors.append(f"t={t}: helical pitch error {helical_err:.6f} m >= {PITCH_TOL} m")
        if "coaxial_error_m" in step and float(step["coaxial_error_m"]) >= COAXIAL_TOL:
            errors.append(
                f"t={t}: coaxial error {float(step['coaxial_error_m']):.6f} m >= {COAXIAL_TOL} m"
            )
        if "min_z" in step and float(step["min_z"]) < 0.0:
            errors.append(f"t={t}: ground penetration min_z={float(step['min_z']):.6f} m < 0.0")
    return errors


def _parse_genus(items: list[str]) -> dict[str, int]:
    res: dict[str, int] = {}
    for item in items:
        if "=" not in item:
            raise ValueError(f"Invalid --expect-genus '{item}', expected NAME=N")
        name, val = item.split("=", 1)
        res[name.strip()] = int(val.strip())
    return res


def _parse_contacts(items: list[str]) -> list[tuple[str, str, float]]:
    res: list[tuple[str, str, float]] = []
    for item in items:
        parts = item.split(":")
        if len(parts) not in (2, 3):
            raise ValueError(f"Invalid --contact '{item}', expected TOP:SUPPORT[:TOL]")
        tol = float(parts[2]) if len(parts) == 3 else DEFAULT_CONTACT_TOL
        res.append((parts[0].strip(), parts[1].strip(), tol))
    return res


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Bob CAD-to-Physics QA Gate")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--pipe", help="Path to .pipe file to evaluate with `bob eval --json`")
    mode.add_argument("--check-kinematics", help="Path to trajectory JSON for FK/contact checks")

    parser.add_argument("--bob-bin", default=None, help="Path to bob binary (default: PATH lookup)")
    parser.add_argument("--material", choices=sorted(MATERIAL_DENSITY), default="steel")
    parser.add_argument("--expect-genus", action="append", default=[], metavar="NAME=N")
    parser.add_argument("--contact", action="append", default=[], metavar="TOP:SUPPORT[:TOL]")
    parser.add_argument("--inertials-out", default=None, help="Write computed inertials JSON to file")
    parser.add_argument("--dry-run", action="store_true", help="Print planned action without running bob")
    args = parser.parse_args(argv)

    if args.check_kinematics:
        kpath = Path(args.check_kinematics)
        if args.dry_run:
            print(json.dumps({"mode": "check-kinematics", "file": str(kpath), "dry_run": True}))
            return 0
        if not kpath.is_file():
            print(f"ERROR: file not found: {kpath}", file=sys.stderr)
            return 2
        data = json.loads(kpath.read_text(encoding="utf-8"))
        errors = validate_kinematics(data)
        print(json.dumps({"ok": not errors, "errors": errors}, indent=2))
        return 0 if not errors else 1

    try:
        expect_genus = _parse_genus(args.expect_genus)
        contacts = _parse_contacts(args.contact)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    bob_bin = args.bob_bin or shutil.which("bob") or "bob"
    cmd = [bob_bin, "eval", "--json", args.pipe]
    if args.dry_run:
        print(json.dumps({"mode": "pipe", "cmd": cmd, "material": args.material, "dry_run": True}))
        return 0

    if not Path(args.pipe).is_file():
        print(f"ERROR: pipe file not found: {args.pipe}", file=sys.stderr)
        return 2

    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        print(f"ERROR: bob eval failed ({proc.returncode}): {proc.stderr.strip()}", file=sys.stderr)
        return proc.returncode

    data = json.loads(proc.stdout)
    errors = validate_bob_eval(data, expect_genus=expect_genus, contacts=contacts)
    inertials = compute_inertials(_extract_parts(data), args.material)

    if args.inertials_out:
        out_path = Path(args.inertials_out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(inertials, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({"ok": not errors, "errors": errors, "inertials": inertials}, indent=2))
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
