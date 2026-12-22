#!/usr/bin/env python3
"""Gate 2: check_urdf, 3x3 inertia audit, Home self-collision & URDF FK vs DH check."""
from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from bob_physics_gate import _capsule_clearance  # noqa: E402
from mesh_inertia import validate_inertia_tensor  # noqa: E402


def _rpy_to_mat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _axis_angle_to_mat(axis: np.ndarray, angle: float) -> np.ndarray:
    a = axis / (np.linalg.norm(axis) + 1e-15)
    x, y, z = float(a[0]), float(a[1]), float(a[2])
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return np.array(
        [
            [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
        ],
        dtype=np.float64,
    )


def _make_tf(rot: np.ndarray, pos: np.ndarray | list[float]) -> np.ndarray:
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = rot
    tf[:3, 3] = pos
    return tf


def _rot_err_deg(r1: np.ndarray, r2: np.ndarray) -> float:
    rel = r1.T @ r2
    tr = float(np.clip((np.trace(rel) - 1.0) * 0.5, -1.0, 1.0))
    return math.degrees(math.acos(tr))


def urdf_fk(urdf_path: str | Path, q_map: dict[str, float], base_link: str, tip_link: str) -> tuple[dict[str, np.ndarray], np.ndarray]:
    """Parse URDF XML and compute world transforms for all links along base->tip."""
    root = ET.parse(urdf_path).getroot()
    joints_by_parent: dict[str, list[ET.Element]] = {}
    for j in root.findall("joint"):
        p = j.find("parent").attrib["link"]
        joints_by_parent.setdefault(p, []).append(j)

    tfs: dict[str, np.ndarray] = {base_link: np.eye(4, dtype=np.float64)}
    stack = [base_link]
    while stack:
        cur = stack.pop()
        for j in joints_by_parent.get(cur, []):
            child = j.find("child").attrib["link"]
            orig = j.find("origin")
            xyz = [float(x) for x in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            t_orig = _make_tf(_rpy_to_mat(*rpy), xyz)

            jtype = j.attrib.get("type", "fixed")
            if jtype == "revolute" or jtype == "continuous":
                axis_el = j.find("axis")
                axis = np.array([float(x) for x in axis_el.attrib.get("xyz", "0 0 1").split()], dtype=np.float64) if axis_el is not None else np.array([0.0, 0.0, 1.0])
                q = float(q_map.get(j.attrib["name"], 0.0))
                t_mot = _make_tf(_axis_angle_to_mat(axis, q), [0.0, 0.0, 0.0])
            elif jtype == "prismatic":
                axis_el = j.find("axis")
                axis = np.array([float(x) for x in axis_el.attrib.get("xyz", "0 0 1").split()], dtype=np.float64) if axis_el is not None else np.array([0.0, 0.0, 1.0])
                q = float(q_map.get(j.attrib["name"], 0.0))
                t_mot = _make_tf(np.eye(3), axis * q)
            else:
                t_mot = np.eye(4, dtype=np.float64)

            tfs[child] = tfs[cur] @ t_orig @ t_mot
            stack.append(child)

    if tip_link not in tfs:
        raise KeyError(f"tip_link '{tip_link}' unreachable from '{base_link}' in URDF")
    return tfs, tfs[tip_link]


def analytic_dh_fk(dh_params: list[dict[str, float]], q_list: list[float]) -> np.ndarray:
    """Compute forward kinematics from Standard DH table [a, alpha, d, theta0]."""
    tf = np.eye(4, dtype=np.float64)
    for row, q in zip(dh_params, q_list):
        a = float(row.get("a", 0.0))
        alpha = float(row.get("alpha", 0.0))
        d = float(row.get("d", 0.0))
        theta = float(row.get("theta0", 0.0)) + float(q)
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        step = np.array(
            [
                [ct, -st * ca, st * sa, a * ct],
                [st, ct * ca, -ct * sa, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        tf = tf @ step
    return tf


def audit_urdf_inertials(urdf_path: str | Path) -> list[str]:
    root = ET.parse(urdf_path).getroot()
    errors: list[str] = []
    for link in root.findall("link"):
        name = link.attrib["name"]
        ine = link.find("inertial")
        if ine is None:
            continue
        mass_el = ine.find("mass")
        in_el = ine.find("inertia")
        if mass_el is None or in_el is None:
            errors.append(f"{name}: missing <mass> or <inertia>")
            continue
        mass = float(mass_el.attrib["value"])
        ixx = float(in_el.attrib["ixx"])
        iyy = float(in_el.attrib["iyy"])
        izz = float(in_el.attrib["izz"])
        ixy = float(in_el.attrib.get("ixy", 0.0))
        ixz = float(in_el.attrib.get("ixz", 0.0))
        iyz = float(in_el.attrib.get("iyz", 0.0))
        # Reject placeholder unit inertia
        if abs(mass - 1.0) < 1e-6 and abs(ixx - iyy) < 1e-9 and abs(iyy - izz) < 1e-9 and abs(ixy) < 1e-12:
            errors.append(f"{name}: suspicious placeholder inertia (mass=1.0, ixx=iyy=izz)")
        mat = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
        for e in validate_inertia_tensor(mass, mat):
            errors.append(f"{name}: {e}")
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Gate 2: check_urdf, inertia, self-collision, FK vs DH")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--pos-tol-mm", type=float, default=0.5)
    parser.add_argument("--ori-tol-deg", type=float, default=0.05)
    args = parser.parse_args(argv)

    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    urdf_path = Path(args.urdf)
    errors: list[str] = []

    # 1) check_urdf
    check_urdf_bin = shutil.which("check_urdf") or "/opt/ros/jazzy/bin/check_urdf"
    check_urdf_ok = False
    if Path(check_urdf_bin).is_file():
        proc = subprocess.run([check_urdf_bin, str(urdf_path)], capture_output=True, text=True, check=False)
        check_urdf_ok = proc.returncode == 0
        if not check_urdf_ok:
            errors.append(f"check_urdf failed: {proc.stdout.strip()} {proc.stderr.strip()}")
    else:
        errors.append(f"check_urdf not found at {check_urdf_bin}")

    # 2) Inertia XML audit
    errors.extend(audit_urdf_inertials(urdf_path))

    # 3) URDF FK vs analytic DH check
    actuated = [j["name"] for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
    base_link = spec["links"][0]["name"]
    tip_link = spec.get("tool0", {}).get("name", spec["links"][-1]["name"])
    dh_params = spec.get("dh_params", [])
    test_configs = spec.get("fk_test_configs", [spec.get("home_q", [0.0] * len(actuated))])

    max_pos_err_mm = 0.0
    max_ori_err_deg = 0.0
    if not dh_params:
        errors.append("missing 'dh_params' in robot_spec.yaml (required for analytic FK vs URDF check)")
    else:
        for idx, q in enumerate(test_configs):
            q_map = dict(zip(actuated, q))
            _, t_urdf = urdf_fk(urdf_path, q_map, base_link, tip_link)
            t_dh = analytic_dh_fk(dh_params, q)
            pos_err_mm = float(np.linalg.norm(t_urdf[:3, 3] - t_dh[:3, 3]) * 1000.0)
            ori_err_deg = _rot_err_deg(t_urdf[:3, :3], t_dh[:3, :3])
            max_pos_err_mm = max(max_pos_err_mm, pos_err_mm)
            max_ori_err_deg = max(max_ori_err_deg, ori_err_deg)
            if pos_err_mm >= args.pos_tol_mm:
                errors.append(f"FK config #{idx}: pos err {pos_err_mm:.4f} mm >= {args.pos_tol_mm} mm")
            if ori_err_deg >= args.ori_tol_deg:
                errors.append(f"FK config #{idx}: ori err {ori_err_deg:.4f} deg >= {args.ori_tol_deg} deg")

    # 4) Home-pose 3D capsule self-collision check (non-adjacent links)
    home_q_map = dict(zip(actuated, spec.get("home_q", [0.0] * len(actuated))))
    tfs, _ = urdf_fk(urdf_path, home_q_map, base_link, tip_link)
    capsules = spec.get("self_collision_capsules", [])
    min_clearance_m = float("inf")
    for i in range(len(capsules)):
        for j in range(i + 2, len(capsules)):
            ci, cj = capsules[i], capsules[j]
            ti = tfs[ci["link"]]
            tj = tfs[cj["link"]]
            p0 = (ti @ np.array([*ci["p0"], 1.0]))[:3].tolist()
            p1 = (ti @ np.array([*ci["p1"], 1.0]))[:3].tolist()
            q0 = (tj @ np.array([*cj["p0"], 1.0]))[:3].tolist()
            q1 = (tj @ np.array([*cj["p1"], 1.0]))[:3].tolist()
            clr = _capsule_clearance({"p0": p0, "p1": p1, "radius": ci["radius"]}, {"p0": q0, "p1": q1, "radius": cj["radius"]})
            min_clearance_m = min(min_clearance_m, clr)
            if clr < 0.003:
                errors.append(f"Home self-collision: {ci['link']} <-> {cj['link']} clearance={clr*1000:.2f} mm < 3.0 mm")

    report = {
        "ok": not errors,
        "gate": "Gate 2 - Kinematics & Inertia",
        "check_urdf_ok": check_urdf_ok,
        "fk_configs_tested": len(test_configs),
        "max_pos_err_mm": max_pos_err_mm,
        "max_ori_err_deg": max_ori_err_deg,
        "home_min_clearance_mm": (min_clearance_m * 1000.0) if math.isfinite(min_clearance_m) else None,
        "errors": errors,
    }
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "gate2_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
