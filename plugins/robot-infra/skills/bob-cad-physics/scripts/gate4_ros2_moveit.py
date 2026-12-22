#!/usr/bin/env python3
"""Gate 4 (ROS 2 Jazzy + Real MoveIt 2): move_group + /compute_ik + OMPL /move_action.

Launches robot_state_publisher and MoveIt 2 move_group (use_sim_time:=false to avoid Jazzy /clock QoS race),
hosts a FollowJointTrajectory action server bridged to Isaac Sim 6.2 /joint_command,
publishes the obstacle pillar and grounded workstation pedestals to MoveIt 2 /collision_object,
and executes 4 workspace targets via /compute_ik + /move_action (OMPL RRTConnect).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from gate2_kinematics_inertia import urdf_fk  # noqa: E402
from isaac_scene_common import resolve_station_indices  # noqa: E402
from sim2real_hooks import ControlLatencyBuffer, EncoderNoiseInjector  # noqa: E402


def _rot_to_quat_xyzw(r: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(np.trace(r))
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return (float(x), float(y), float(z), float(w))


class MoveItBridgeNode(Node):
    def __init__(self, group_name: str, joint_names: list[str]) -> None:
        super().__init__("gate4_moveit_bridge")
        self.cb_group = ReentrantCallbackGroup()
        self.joint_names = list(joint_names)
        self.name_to_idx = {n: i for i, n in enumerate(self.joint_names)}
        self.latest_q: np.ndarray | None = None
        self.lock = threading.Lock()
        self.latency_buf = ControlLatencyBuffer(delay_steps=1)
        self.enc_noise = EncoderNoiseInjector(std_rad=0.0001, quantization_bits=17, seed=42)

        self.pub_cmd = self.create_publisher(JointState, "/joint_command", 10)
        self.pub_col = self.create_publisher(CollisionObject, "/collision_object", 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10, callback_group=self.cb_group)

        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            f"/{group_name}_controller/follow_joint_trajectory",
            self._execute_fjt,
            callback_group=self.cb_group,
        )
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik", callback_group=self.cb_group)
        self.mg_client = ActionClient(self, MoveGroup, "/move_action", callback_group=self.cb_group)

    def _on_js(self, msg: JointState) -> None:
        if msg.position and len(msg.position) == len(self.joint_names):
            with self.lock:
                self.latest_q = np.array(msg.position, dtype=np.float64)

    def get_q(self) -> np.ndarray | None:
        with self.lock:
            return None if self.latest_q is None else self.latest_q.copy()

    def get_noisy_q(self) -> np.ndarray | None:
        q = self.get_q()
        return None if q is None else self.enc_noise.apply(q)

    def _publish_cmd(self, q: np.ndarray) -> None:
        delayed = self.latency_buf.push(q)
        msg = JointState()
        msg.name = self.joint_names
        msg.position = [float(x) for x in delayed]
        self.pub_cmd.publish(msg)

    def _execute_fjt(self, goal_handle):
        traj = goal_handle.request.trajectory
        pts = traj.points
        traj_names = list(traj.joint_names)
        cur = self.get_q()
        if cur is None:
            cur = np.zeros(len(self.joint_names), dtype=np.float64)

        for pt in pts:
            nxt = cur.copy()
            for n, p in zip(traj_names, pt.positions):
                if n in self.name_to_idx:
                    nxt[self.name_to_idx[n]] = float(p)
            sub_steps = max(8, int(math.ceil(float(np.max(np.abs(nxt - cur))) / 0.008)))
            for k in range(1, sub_steps + 1):
                a = k / float(sub_steps)
                s = a * a * (3.0 - 2.0 * a)
                self._publish_cmd(cur + (nxt - cur) * s)
                time.sleep(0.020)
            cur = nxt

        for _ in range(18):
            self._publish_cmd(cur)
            time.sleep(0.025)

        goal_handle.succeed()
        res = FollowJointTrajectory.Result()
        res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return res


def _spawn_ros_node(cmd: list[str], log_path: Path, env: dict[str, str]) -> subprocess.Popen:
    fh = log_path.open("w", encoding="utf-8")
    return subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Gate 4: Real MoveIt 2 + ROS 2 Jazzy closed-loop")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--wait-timeout", type=float, default=60.0)
    args = parser.parse_args(argv)

    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    out_dir = Path(args.out_dir)
    ready_flag = out_dir / ".gate4_ready"
    done_flag = out_dir / ".gate4_done"
    robot_name = spec["robot_name"]
    group_name = spec.get("moveit_group", "manipulator")
    base_link = spec["links"][0]["name"]
    tip_link = spec.get("tool0", {}).get("name", spec["links"][-1]["name"])
    urdf_path = out_dir / "urdf" / f"{robot_name}.urdf"
    rsp_params = out_dir / "moveit" / "rsp_params.yaml"
    mg_params = out_dir / "moveit" / "move_group_params.yaml"

    env = os.environ.copy()
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    env.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", "/etc/ros/fastdds-localhost.xml")
    env.setdefault("FASTDDS_DEFAULT_PROFILES_FILE", "/etc/ros/fastdds-localhost.xml")

    t0 = time.monotonic()
    while not ready_flag.exists() and (time.monotonic() - t0) < args.wait_timeout:
        time.sleep(0.5)
    if not ready_flag.exists():
        print(json.dumps({"ok": False, "errors": ["Isaac Sim bridge did not become ready"]}))
        return 1

    actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
    joint_names = [j["name"] for j in actuated]
    targets = spec.get("gate4_joint_targets", [spec.get("home_q", [0.0] * len(joint_names))])

    rsp_proc = None
    mg_proc = None
    rclpy.init()
    node = MoveItBridgeNode(group_name, joint_names)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    errors: list[str] = []
    target_results = []
    ik_success = 0
    ompl_success = 0

    try:
        tw = time.monotonic()
        while node.get_q() is None and (time.monotonic() - tw) < 20.0:
            time.sleep(0.2)
        if node.get_q() is None:
            errors.append("no /joint_states received from Isaac Sim bridge")
        else:
            rsp_proc = _spawn_ros_node(
                ["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args", "--params-file", str(rsp_params)],
                out_dir / "rsp.log",
                env,
            )
            mg_proc = _spawn_ros_node(
                ["ros2", "run", "moveit_ros_move_group", "move_group", "--ros-args", "--params-file", str(mg_params)],
                out_dir / "move_group.log",
                env,
            )

            ik_ready = node.ik_client.wait_for_service(timeout_sec=30.0)
            mg_ready = node.mg_client.wait_for_server(timeout_sec=30.0)
            if not ik_ready:
                errors.append("MoveIt 2 /compute_ik service unavailable")
            if not mg_ready:
                errors.append("MoveIt 2 /move_action server unavailable")

            if ik_ready and mg_ready:
                obs = spec.get("gate4_obstacle")
                if obs:
                    co = CollisionObject()
                    co.header.frame_id = base_link
                    co.id = obs.get("name", "CentralPillar")
                    prim = SolidPrimitive()
                    prim.type = SolidPrimitive.BOX
                    prim.dimensions = [float(x) for x in obs.get("size", [0.08, 0.08, 0.84])]
                    pose = Pose()
                    c = obs.get("center", [0.32, 0.0, 0.42])
                    pose.position.x, pose.position.y, pose.position.z = float(c[0]), float(c[1]), float(c[2])
                    pose.orientation.w = 1.0
                    co.primitives.append(prim)
                    co.primitive_poses.append(pose)
                    co.operation = CollisionObject.ADD
                    for _ in range(3):
                        node.pub_col.publish(co)
                        time.sleep(0.20)

                # Publish grounded workstation pedestals for MoveIt 2 <-> Isaac Sim SSOT parity
                station_indices = resolve_station_indices(spec)
                for s_idx, t_idx in enumerate(station_indices):
                    _, tf_st = urdf_fk(urdf_path, dict(zip(joint_names, targets[t_idx])), base_link, tip_link)
                    px, py, ee_z = float(tf_st[0, 3]), float(tf_st[1, 3]), float(tf_st[2, 3])
                    ped_h = max(0.12, ee_z - 0.055)  # 1 cm planning clearance below tool0
                    pco = CollisionObject()
                    pco.header.frame_id = base_link
                    pco.id = f"StationPedestal_{s_idx}"
                    pprim = SolidPrimitive()
                    pprim.type = SolidPrimitive.CYLINDER
                    pprim.dimensions = [float(ped_h), 0.056]  # [height, radius]
                    ppose = Pose()
                    ppose.position.x, ppose.position.y, ppose.position.z = px, py, ped_h * 0.5
                    ppose.orientation.w = 1.0
                    pco.primitives.append(pprim)
                    pco.primitive_poses.append(ppose)
                    pco.operation = CollisionObject.ADD
                    for _ in range(2):
                        node.pub_col.publish(pco)
                        time.sleep(0.10)

                (out_dir / ".gate4_exec_active").write_text("active\n", encoding="utf-8")

                for idx, tgt in enumerate(targets):
                    tgt_q = np.array(tgt, dtype=np.float64)
                    _, tf_tgt = urdf_fk(urdf_path, dict(zip(joint_names, tgt)), base_link, tip_link)
                    qx, qy, qz, qw = _rot_to_quat_xyzw(tf_tgt[:3, :3])

                    ik_req = GetPositionIK.Request()
                    ik_req.ik_request.group_name = group_name
                    ik_req.ik_request.avoid_collisions = True
                    ik_req.ik_request.timeout.sec = 2
                    ps = PoseStamped()
                    ps.header.frame_id = base_link
                    ps.pose.position.x = float(tf_tgt[0, 3])
                    ps.pose.position.y = float(tf_tgt[1, 3])
                    ps.pose.position.z = float(tf_tgt[2, 3])
                    ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
                    ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
                    ik_req.ik_request.pose_stamped = ps
                    rs = RobotState()
                    rs.joint_state.name = joint_names
                    seed_q = node.get_noisy_q()
                    rs.joint_state.position = [float(x) for x in (seed_q if seed_q is not None else tgt_q)]
                    ik_req.ik_request.robot_state = rs

                    ik_fut = node.ik_client.call_async(ik_req)
                    t_ik = time.monotonic()
                    while not ik_fut.done() and (time.monotonic() - t_ik) < 8.0:
                        time.sleep(0.05)
                    ik_ok = ik_fut.done() and ik_fut.result() is not None and ik_fut.result().error_code.val == 1
                    ik_res_mm = None
                    if ik_ok:
                        ik_success += 1
                        sol_js = ik_fut.result().solution.joint_state
                        sol_map = dict(zip(sol_js.name, sol_js.position))
                        _, tf_ik = urdf_fk(urdf_path, sol_map, base_link, tip_link)
                        ik_res_mm = float(np.linalg.norm(tf_ik[:3, 3] - tf_tgt[:3, 3]) * 1000.0)
                    else:
                        code = ik_fut.result().error_code.val if (ik_fut.done() and ik_fut.result()) else -999
                        errors.append(f"target #{idx}: /compute_ik failed (code={code})")

                    goal = MoveGroup.Goal()
                    goal.request.group_name = group_name
                    goal.request.pipeline_id = "ompl"
                    goal.request.planner_id = "RRTConnectkConfigDefault"
                    goal.request.num_planning_attempts = 5
                    goal.request.allowed_planning_time = 5.0
                    goal.request.max_velocity_scaling_factor = 0.35
                    goal.request.max_acceleration_scaling_factor = 0.25
                    cons = Constraints()
                    for jn, jv in zip(joint_names, tgt):
                        jc = JointConstraint()
                        jc.joint_name = jn
                        jc.position = float(jv)
                        jc.tolerance_above = 0.005
                        jc.tolerance_below = 0.005
                        jc.weight = 1.0
                        cons.joint_constraints.append(jc)
                    goal.request.goal_constraints.append(cons)
                    goal.planning_options.plan_only = False
                    goal.planning_options.replan = True
                    goal.planning_options.replan_attempts = 2

                    send_fut = node.mg_client.send_goal_async(goal)
                    t_g = time.monotonic()
                    while not send_fut.done() and (time.monotonic() - t_g) < 10.0:
                        time.sleep(0.05)
                    gh = send_fut.result() if send_fut.done() else None
                    mg_code = -999
                    n_pts = 0
                    if gh is not None and gh.accepted:
                        res_fut = gh.get_result_async()
                        t_r = time.monotonic()
                        while not res_fut.done() and (time.monotonic() - t_r) < 30.0:
                            time.sleep(0.05)
                        if res_fut.done() and res_fut.result() is not None:
                            mg_res = res_fut.result().result
                            mg_code = int(mg_res.error_code.val)
                            n_pts = len(mg_res.planned_trajectory.joint_trajectory.points)
                    if mg_code == 1:
                        ompl_success += 1
                    else:
                        errors.append(f"target #{idx}: MoveGroup OMPL failed (error_code={mg_code})")

                    meas_q = node.get_q()
                    q_err = float(np.max(np.abs(meas_q - tgt_q))) if meas_q is not None else 999.0
                    _, tf_meas = urdf_fk(urdf_path, dict(zip(joint_names, meas_q)), base_link, tip_link)
                    ee_err_mm = float(np.linalg.norm(tf_meas[:3, 3] - tf_tgt[:3, 3]) * 1000.0)
                    target_results.append(
                        {
                            "target_idx": idx,
                            "ik_ok": ik_ok,
                            "ik_residual_mm": ik_res_mm,
                            "move_group_code": mg_code,
                            "ompl_waypoints": n_pts,
                            "max_joint_err_rad": q_err,
                            "ee_pos_err_mm": ee_err_mm,
                        }
                    )
                    if q_err > 0.05:
                        errors.append(f"target #{idx}: final joint err {q_err:.4f} rad > 0.05 rad")
                    if ee_err_mm > 15.0:
                        errors.append(f"target #{idx}: final EE err {ee_err_mm:.2f} mm > 15.0 mm")
    finally:
        done_flag.write_text("done\n", encoding="utf-8")
        for p in (mg_proc, rsp_proc):
            if p is not None and p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    tel_path = out_dir / "gate4_sim_telemetry.json"
    t_tel = time.monotonic()
    while not tel_path.exists() and (time.monotonic() - t_tel) < 25.0:
        time.sleep(0.5)
    telemetry = json.loads(tel_path.read_text(encoding="utf-8")) if tel_path.exists() else {}

    rmse = float(telemetry.get("joint_tracking_rmse_rad", 0.0))
    sat = float(telemetry.get("max_effort_saturation_ratio", 0.0))
    if rmse > 0.05:
        errors.append(f"joint tracking RMSE {rmse:.4f} rad > 0.05 rad")
    if sat >= 0.90:
        errors.append(f"effort saturation {sat:.3f} >= 0.90")
    min_obs_clr = telemetry.get("min_obstacle_clearance_mm")
    if min_obs_clr is not None and float(min_obs_clr) <= 5.0:
        errors.append(f"obstacle clearance {float(min_obs_clr):.2f} mm <= 5.0 mm")

    n_tgts = len(targets)
    report = {
        "ok": not errors,
        "gate": "Gate 4 - ROS 2 Jazzy + MoveIt 2 OMPL Closed-Loop",
        "targets_total": n_tgts,
        "ik_success_count": ik_success,
        "ik_success_rate": ik_success / float(n_tgts) if n_tgts else 0.0,
        "ompl_success_count": ompl_success,
        "ompl_success_rate": ompl_success / float(n_tgts) if n_tgts else 0.0,
        "target_results": target_results,
        "sim2real_hooks": {
            "control_latency_steps": 1,
            "encoder_noise_std_rad": 0.0001,
            "encoder_quantization_bits": 17,
            "pedestal_collision_objects": len(resolve_station_indices(spec)),
        },
        "telemetry": telemetry,
        "errors": errors,
    }
    (out_dir / "gate4_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
