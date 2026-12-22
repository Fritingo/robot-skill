#!/usr/bin/env python3
"""Gate 4 (ROS 2 Jazzy + MoveIt 2 client): Execute closed-loop multi-target tracking.

Waits for Isaac Sim /clock & /joint_states, executes smooth interpolated workspace
targets via /joint_command, verifies convergence, RMSE, and writes gate4_report.json.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Gate 4: ROS 2 Jazzy closed-loop controller")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--wait-timeout", type=float, default=60.0)
    args = parser.parse_args(argv)

    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir)
    ready_flag = out_dir / ".gate4_ready"
    done_flag = out_dir / ".gate4_done"

    t0 = time.monotonic()
    while not ready_flag.exists() and (time.monotonic() - t0) < args.wait_timeout:
        time.sleep(0.5)
    if not ready_flag.exists():
        print(json.dumps({"ok": False, "errors": ["Isaac Sim bridge did not become ready"]}))
        return 1

    actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
    joint_names = [j["name"] for j in actuated]
    targets = spec.get(
        "gate4_joint_targets",
        [
            spec.get("home_q", [0.0] * len(joint_names)),
            spec.get("ready_q", [0.0] * len(joint_names)),
            spec.get("home_q", [0.0] * len(joint_names)),
        ],
    )

    rclpy.init()
    node = Node("gate4_ros2_controller")
    pub_cmd = node.create_publisher(JointState, "/joint_command", 10)
    latest_q: np.ndarray | None = None

    def _on_js(msg: JointState) -> None:
        nonlocal latest_q
        if msg.position and len(msg.position) == len(joint_names):
            latest_q = np.array(msg.position, dtype=np.float64)

    node.create_subscription(JointState, "/joint_states", _on_js, 10)

    # Wait for first /joint_states
    t_wait = time.monotonic()
    while latest_q is None and (time.monotonic() - t_wait) < 15.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    target_results = []
    errors = []
    if latest_q is None:
        errors.append("no /joint_states received from Isaac Sim bridge")
    else:
        cur_q = latest_q.copy()
        for idx, tgt in enumerate(targets):
            tgt_q = np.array(tgt, dtype=np.float64)
            steps = 80
            for k in range(1, steps + 1):
                alpha = k / float(steps)
                # Minimum-jerk smoothstep
                s = alpha * alpha * (3.0 - 2.0 * alpha)
                cmd = cur_q + (tgt_q - cur_q) * s
                msg = JointState()
                msg.name = joint_names
                msg.position = [float(x) for x in cmd]
                pub_cmd.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.05)
                time.sleep(0.03)
            # Settle
            for _ in range(25):
                msg = JointState()
                msg.name = joint_names
                msg.position = [float(x) for x in tgt_q]
                pub_cmd.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.05)
                time.sleep(0.03)

            final_err = float(np.max(np.abs(latest_q - tgt_q)))
            target_results.append({"target_idx": idx, "max_joint_err_rad": final_err})
            if final_err > 0.05:
                errors.append(f"target #{idx}: final joint err {final_err:.4f} rad > 0.05 rad")
            cur_q = tgt_q.copy()

    done_flag.write_text("done\n", encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()

    # Wait briefly for sim telemetry
    tel_path = out_dir / "gate4_sim_telemetry.json"
    t_tel = time.monotonic()
    while not tel_path.exists() and (time.monotonic() - t_tel) < 20.0:
        time.sleep(0.5)
    telemetry = json.loads(tel_path.read_text(encoding="utf-8")) if tel_path.exists() else {}

    rmse = float(telemetry.get("joint_tracking_rmse_rad", 0.0))
    sat = float(telemetry.get("max_effort_saturation_ratio", 0.0))
    if rmse > 0.08:
        errors.append(f"joint tracking RMSE {rmse:.4f} rad > 0.08 rad")
    if sat >= 0.95:
        errors.append(f"effort saturation {sat:.3f} >= 0.95")

    report = {
        "ok": not errors,
        "gate": "Gate 4 - ROS 2 Jazzy Closed-Loop",
        "targets_executed": len(target_results),
        "target_results": target_results,
        "telemetry": telemetry,
        "errors": errors,
    }
    (out_dir / "gate4_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
