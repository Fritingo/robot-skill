#!/usr/bin/env python3
"""Bob CAD-to-Physics & Production Sim-to-Real QA Gate (Python 3.10+ stdlib only).

Mode 1 (--pipe): runs `bob eval --json FILE.pipe` and checks watertight, warnings,
  components == 1, required parts, expected genus, vertical bbox contact, and
  computes volume-derived mass/inertia.
Mode 2 (--check-kinematics): validates per-timestep FK(q) link attachment,
  nut-to-socket seating, actuated gripper flush contact & axis alignment,
  inter-arm tool clearance, fixture grounding, helical pitch law, coaxial error,
  servo velocity/acceleration limits, and ground clearance.
Mode 3 (--check-sim2real): validates production PhysX TGS solver, material
  friction/restitution, actuator PD/armature/effort, positive diagonal inertials,
  and domain randomization ranges.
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
    "al6061": 2700.0,
    "aluminum": 2700.0,
    "ss304": 7930.0,
    "steel": 7850.0,
    "cfrp": 1600.0,
    "brass": 8500.0,
    "titanium": 4430.0,
    "abs": 1040.0,
}

DEFAULT_CONTACT_TOL = 1e-3
LINK_DETACH_TOL = 1e-4
SEATING_TOL = 1e-3
PITCH_TOL = 1e-3
COAXIAL_TOL = 1e-3
CLAMP_JAW_GAP_TOL = 5e-4
CLAMP_CENTER_TOL = 1e-3
CLAMP_AXIS_ALIGN_TOL_DEG = 1.0
INTER_ARM_CLEARANCE_MIN = 3e-3
WORKPIECE_SUPPORT_GAP_TOL = 5e-4
MAX_JOINT_VEL_RAD_S = 3.14
MAX_JOINT_ACC_RAD_S2 = 12.0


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
    require_parts: list[str] | None = None,
) -> list[str]:
    errors: list[str] = []
    warnings = data.get("warnings") or []
    if warnings:
        errors.append(f"bob eval warnings non-empty: {warnings}")

    parts = _extract_parts(data)
    if not parts:
        errors.append("bob eval returned no parts")
        return errors

    for req in require_parts or []:
        if req not in parts:
            errors.append(f"required part missing from bob eval output: {req}")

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


def _dot(a: list[float], b: list[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: list[float], b: list[float]) -> list[float]:
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _segment_distance(p0: list[float], p1: list[float], q0: list[float], q1: list[float]) -> float:
    """Exact minimum 3D Euclidean distance between segments [p0, p1] and [q0, q1]."""
    d1 = _sub(p1, p0)
    d2 = _sub(q1, q0)
    r = _sub(p0, q0)
    a = _dot(d1, d1)
    e = _dot(d2, d2)
    f = _dot(d2, r)
    eps = 1e-12
    if a <= eps and e <= eps:
        return math.sqrt(_dot(r, r))
    if a <= eps:
        s = 0.0
        t = max(0.0, min(1.0, f / e))
    else:
        c = _dot(d1, r)
        if e <= eps:
            t = 0.0
            s = max(0.0, min(1.0, -c / a))
        else:
            b = _dot(d1, d2)
            denom = a * e - b * b
            s = max(0.0, min(1.0, (b * f - c * e) / denom)) if denom > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t = 0.0
                s = max(0.0, min(1.0, -c / a))
            elif t > 1.0:
                t = 1.0
                s = max(0.0, min(1.0, (b - c) / a))
    cp = [p0[i] + d1[i] * s - (q0[i] + d2[i] * t) for i in range(3)]
    return math.sqrt(_dot(cp, cp))


def _capsule_clearance(c1: dict, c2: dict) -> float:
    dist = _segment_distance(c1["p0"], c1["p1"], c2["p0"], c2["p1"])
    return dist - float(c1.get("radius", 0.0)) - float(c2.get("radius", 0.0))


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
        if step.get("clamp_grasped"):
            if "clamp_jaw_gap_error_m" in step and float(step["clamp_jaw_gap_error_m"]) > CLAMP_JAW_GAP_TOL:
                errors.append(
                    f"t={t}: clamp jaw gap error {float(step['clamp_jaw_gap_error_m']):.6f} m > {CLAMP_JAW_GAP_TOL} m"
                )
            if "clamp_center_error_m" in step and float(step["clamp_center_error_m"]) > CLAMP_CENTER_TOL:
                errors.append(
                    f"t={t}: clamp center error {float(step['clamp_center_error_m']):.6f} m > {CLAMP_CENTER_TOL} m"
                )
            if (
                "clamp_axis_alignment_deg" in step
                and float(step["clamp_axis_alignment_deg"]) > CLAMP_AXIS_ALIGN_TOL_DEG
            ):
                errors.append(
                    f"t={t}: clamp axis misalignment {float(step['clamp_axis_alignment_deg']):.3f} deg > {CLAMP_AXIS_ALIGN_TOL_DEG} deg"
                )
        if "inter_arm_clearance_m" in step and float(step["inter_arm_clearance_m"]) < INTER_ARM_CLEARANCE_MIN:
            errors.append(
                f"t={t}: inter-arm clearance {float(step['inter_arm_clearance_m']):.6f} m < {INTER_ARM_CLEARANCE_MIN} m"
            )
        if "left_capsules" in step and "right_capsules" in step:
            for lc in step["left_capsules"]:
                for rc in step["right_capsules"]:
                    clr = _capsule_clearance(lc, rc)
                    if clr < INTER_ARM_CLEARANCE_MIN:
                        errors.append(
                            f"t={t}: 3D capsule collision {lc.get('name','L')} <-> {rc.get('name','R')} "
                            f"clearance={clr:.6f} m < {INTER_ARM_CLEARANCE_MIN} m"
                        )
        if (
            "workpiece_support_gap_m" in step
            and float(step["workpiece_support_gap_m"]) > WORKPIECE_SUPPORT_GAP_TOL
        ):
            errors.append(
                f"t={t}: workpiece support gap {float(step['workpiece_support_gap_m']):.6f} m > {WORKPIECE_SUPPORT_GAP_TOL} m"
            )
        if "max_joint_vel_rad_s" in step and float(step["max_joint_vel_rad_s"]) > MAX_JOINT_VEL_RAD_S:
            errors.append(
                f"t={t}: max joint vel {float(step['max_joint_vel_rad_s']):.3f} rad/s > {MAX_JOINT_VEL_RAD_S} rad/s"
            )
        if "max_joint_acc_rad_s2" in step and float(step["max_joint_acc_rad_s2"]) > MAX_JOINT_ACC_RAD_S2:
            errors.append(
                f"t={t}: max joint acc {float(step['max_joint_acc_rad_s2']):.3f} rad/s^2 > {MAX_JOINT_ACC_RAD_S2} rad/s^2"
            )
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


def validate_sim2real(data: dict) -> list[str]:
    errors: list[str] = []

    physx = data.get("physx")
    if not isinstance(physx, dict):
        errors.append("missing 'physx' section")
    else:
        if physx.get("solver_type") != "TGS":
            errors.append(f"physx.solver_type must be 'TGS', got {physx.get('solver_type')!r}")
        if int(physx.get("position_iterations", 0)) < 16:
            errors.append("physx.position_iterations must be >= 16")
        if int(physx.get("velocity_iterations", 0)) < 4:
            errors.append("physx.velocity_iterations must be >= 4")
        dt = float(physx.get("dt", 1.0))
        if dt <= 0.0 or dt > (1.0 / 240.0) + 1e-9:
            errors.append(f"physx.dt must be <= 1/240 (0.004167s), got {dt}")
        if physx.get("enable_ccd") is not True:
            errors.append("physx.enable_ccd must be true")
        if float(physx.get("contact_offset", 1.0)) > 0.003:
            errors.append("physx.contact_offset must be <= 0.003 m")
        if float(physx.get("rest_offset", -1.0)) != 0.0:
            errors.append("physx.rest_offset must be 0.0")

    materials = data.get("materials")
    if not isinstance(materials, dict) or not materials:
        errors.append("missing non-empty 'materials' section")
    else:
        for name, mat in materials.items():
            sf = float(mat.get("static_friction", 0.0))
            df = float(mat.get("dynamic_friction", 0.0))
            rest = float(mat.get("restitution", -1.0))
            if df <= 0.0 or sf < df:
                errors.append(f"material '{name}': require static_friction >= dynamic_friction > 0")
            if rest < 0.0 or rest > 0.1:
                errors.append(f"material '{name}': restitution {rest} outside [0.0, 0.1]")

    actuators = data.get("actuators")
    if not isinstance(actuators, dict) or not actuators:
        errors.append("missing non-empty 'actuators' section")
    else:
        for name, act in actuators.items():
            for field in ("stiffness", "damping", "max_effort", "max_velocity", "armature"):
                if float(act.get(field, 0.0)) <= 0.0:
                    errors.append(f"actuator '{name}': {field} must be > 0")

    inertials = data.get("inertials")
    if not isinstance(inertials, dict) or not inertials:
        errors.append("missing non-empty 'inertials' section")
    else:
        for name, ine in inertials.items():
            if float(ine.get("mass_kg", 0.0)) <= 0.0:
                errors.append(f"inertial '{name}': mass_kg must be > 0")
            for field in ("ixx", "iyy", "izz"):
                if float(ine.get(field, 0.0)) <= 0.0:
                    errors.append(f"inertial '{name}': {field} must be > 0")

    dr = data.get("domain_randomization")
    if not isinstance(dr, dict):
        errors.append("missing 'domain_randomization' section")
    else:
        if float(dr.get("pose_noise_m", 0.0)) <= 0.0:
            errors.append("domain_randomization.pose_noise_m must be > 0")
        for key in ("friction_scale_range", "mass_scale_range"):
            rng = dr.get(key)
            if not isinstance(rng, list) or len(rng) != 2 or not (0.0 < float(rng[0]) < 1.0 < float(rng[1])):
                errors.append(f"domain_randomization.{key} must be [lo, hi] with 0 < lo < 1 < hi")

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


def _parse_require_parts(items: list[str]) -> list[str]:
    out: list[str] = []
    for item in items:
        for p in item.split(","):
            s = p.strip()
            if s:
                out.append(s)
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Bob CAD-to-Physics & Sim-to-Real QA Gate")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--pipe", help="Path to .pipe file to evaluate with `bob eval --json`")
    mode.add_argument("--check-kinematics", help="Path to trajectory JSON for FK/contact/clearance checks")
    mode.add_argument("--check-sim2real", help="Path to production sim-to-real physics spec JSON")

    parser.add_argument("--bob-bin", default=None, help="Path to bob binary (default: PATH lookup)")
    parser.add_argument("--material", choices=sorted(MATERIAL_DENSITY), default="steel")
    parser.add_argument("--expect-genus", action="append", default=[], metavar="NAME=N")
    parser.add_argument("--contact", action="append", default=[], metavar="TOP:SUPPORT[:TOL]")
    parser.add_argument("--require-parts", action="append", default=[], metavar="PART[,PART...]")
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

    if args.check_sim2real:
        spath = Path(args.check_sim2real)
        if args.dry_run:
            print(json.dumps({"mode": "check-sim2real", "file": str(spath), "dry_run": True}))
            return 0
        if not spath.is_file():
            print(f"ERROR: file not found: {spath}", file=sys.stderr)
            return 2
        data = json.loads(spath.read_text(encoding="utf-8"))
        errors = validate_sim2real(data)
        print(json.dumps({"ok": not errors, "errors": errors}, indent=2))
        return 0 if not errors else 1

    try:
        expect_genus = _parse_genus(args.expect_genus)
        contacts = _parse_contacts(args.contact)
        require_parts = _parse_require_parts(args.require_parts)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    bob_bin = args.bob_bin or shutil.which("bob") or "bob"
    cmd = [bob_bin, "eval", "--json", args.pipe]
    if args.dry_run:
        print(json.dumps({"mode": "pipe", "cmd": cmd, "material": args.material, "require_parts": require_parts, "dry_run": True}))
        return 0

    if not Path(args.pipe).is_file():
        print(f"ERROR: pipe file not found: {args.pipe}", file=sys.stderr)
        return 2

    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        print(f"ERROR: bob eval failed ({proc.returncode}): {proc.stderr.strip()}", file=sys.stderr)
        return proc.returncode

    data = json.loads(proc.stdout)
    errors = validate_bob_eval(data, expect_genus=expect_genus, contacts=contacts, require_parts=require_parts)
    inertials = compute_inertials(_extract_parts(data), args.material)

    if args.inertials_out:
        out_path = Path(args.inertials_out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(inertials, indent=2) + "\n", encoding="utf-8")

    print(json.dumps({"ok": not errors, "errors": errors, "inertials": inertials}, indent=2))
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())
