#!/usr/bin/env python3
"""One-Shot End-to-End Orchestrator: Bob -> Gate 1 -> Blender 4.5 -> URDF -> Gate 2 -> Gate 3 -> Gate 4."""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent


def _run(cmd: list[str], label: str, env: dict[str, str] | None = None) -> None:
    print(f"\n=== [{label}] ===\n$ {' '.join(cmd)}", flush=True)
    proc = subprocess.run(cmd, env=env, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"{label} failed with exit code {proc.returncode}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="One-Shot Bob->Blender->URDF->Isaac Sim->ROS 2 Pipeline")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--pipes-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--from-gate", type=int, default=1, choices=[1, 2, 3, 4])
    args = parser.parse_args(argv)

    spec = Path(args.spec).resolve()
    pipes_dir = Path(args.pipes_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    if args.clean and out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    import yaml

    robot_name = yaml.safe_load(spec.read_text(encoding="utf-8"))["robot_name"]
    urdf_path = out_dir / "urdf" / f"{robot_name}.urdf"

    if args.from_gate <= 1:
        _run(
            [
                sys.executable, str(SCRIPT_DIR / "gate1_cad.py"),
                "--spec", str(spec),
                "--pipes-dir", str(pipes_dir),
                "--out-dir", str(out_dir),
            ],
            "Gate 1: Bob CAD & Watertight + Exact 3x3 Inertials",
        )
        _run(
            [
                "blender", "--background", "--python-exit-code", "1",
                "--python", str(SCRIPT_DIR / "blender_bob_to_usd.py"),
                "--",
                "--meshes-dir", str(out_dir / "meshes"),
                "--gate1-json", str(out_dir / "gate1_report.json"),
                "--out-dir", str(out_dir / "blender"),
            ],
            "Blender 4.5: UV + PBR Bake + Convex Collision + USD",
        )
        _run(
            [
                sys.executable, str(SCRIPT_DIR / "build_urdf_from_spec.py"),
                "--spec", str(spec),
                "--inertials", str(out_dir / "inertials.json"),
                "--visual-dir", str(out_dir / "blender" / "visual"),
                "--collision-dir", str(out_dir / "blender" / "collision"),
                "--out-dir", str(out_dir),
            ],
            "Build REP-103 URDF + MoveIt 2 SRDF/YAML",
        )

    if args.from_gate <= 2:
        _run(
            [
                sys.executable, str(SCRIPT_DIR / "gate2_kinematics_inertia.py"),
                "--spec", str(spec),
                "--urdf", str(urdf_path),
                "--out-dir", str(out_dir),
            ],
            "Gate 2: check_urdf + Inertia + Self-Collision + FK vs DH",
        )

    if args.from_gate <= 3:
        _run(
            [
                "/opt/isaac-sim/python.sh",
                str(SCRIPT_DIR / "gate3_isaac_physics.py"),
                "--",
                "--spec", str(spec),
                "--urdf", str(urdf_path),
                "--out-dir", str(out_dir),
            ],
            "Gate 3: Isaac Sim 6.2 PhysX TGS Stability",
        )

    if args.from_gate <= 4:
        env = os.environ.copy()
        env["ISAAC_ENABLE_ROS2_BRIDGE"] = "1"
        sim_cmd = [
            "/opt/isaac-sim/python.sh",
            str(SCRIPT_DIR / "gate4_isaac_ros2_sim.py"),
            "--",
            "--spec", str(spec),
            "--urdf", str(urdf_path),
            "--out-dir", str(out_dir),
        ]
        print(f"\n=== [Gate 4: Isaac Sim 6.2 ROS 2 Bridge + Controller] ===", flush=True)
        sim_proc = subprocess.Popen(sim_cmd, env=env)
        try:
            ctrl_rc = subprocess.call(
                [
                    sys.executable, str(SCRIPT_DIR / "gate4_ros2_moveit.py"),
                    "--spec", str(spec),
                    "--out-dir", str(out_dir),
                ],
                env=env,
            )
            sim_proc.wait(timeout=90)
            if ctrl_rc != 0:
                raise RuntimeError(f"Gate 4 controller failed with exit code {ctrl_rc}")
        finally:
            if sim_proc.poll() is None:
                sim_proc.terminate()

    print(json.dumps({"ok": True, "out_dir": str(out_dir)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
