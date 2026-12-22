#!/usr/bin/env python3
"""Generate REP-103 URDF and MoveIt 2 SRDF/YAML config from robot_spec.yaml."""
from __future__ import annotations

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import yaml

MATERIAL_RGBA: dict[str, str] = {
    "al6061": "0.72 0.74 0.78 1.0",
    "aluminum": "0.72 0.74 0.78 1.0",
    "ss304": "0.64 0.65 0.67 1.0",
    "steel": "0.50 0.52 0.55 1.0",
    "cfrp": "0.14 0.15 0.17 1.0",
    "brass": "0.82 0.64 0.24 1.0",
    "dark_anodized": "0.14 0.17 0.22 1.0",
    "safety_orange": "0.88 0.34 0.06 1.0",
    "abs": "0.20 0.24 0.30 1.0",
}


def _fmt_vec(vals: list[float] | tuple[float, ...], prec: int = 6) -> str:
    return " ".join(f"{float(v):.{prec}f}" for v in vals)


def _indent_xml(elem: ET.Element, level: int = 0) -> None:
    i = "\n" + level * "  "
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + "  "
        if not elem.tail or not elem.tail.strip():
            elem.tail = i
        for child in elem:
            _indent_xml(child, level + 1)
        if not elem[-1].tail or not elem[-1].tail.strip():
            elem[-1].tail = i
    else:
        if level and (not elem.tail or not elem.tail.strip()):
            elem.tail = i


def build_urdf(
    spec: dict[str, Any],
    inertials: dict[str, Any],
    visual_dir: Path,
    collision_dir: Path,
    use_obj_visual: bool = True,
) -> ET.Element:
    robot = ET.Element("robot", name=spec["robot_name"])
    world_link = spec.get("root_link", "world")
    ET.SubElement(robot, "link", name=world_link)

    for link_spec in spec["links"]:
        name = link_spec["name"]
        ine = inertials[name]
        mat_key = link_spec.get("visual_material") or link_spec.get("material", "al6061")
        rgba = MATERIAL_RGBA.get(mat_key, "0.72 0.74 0.78 1.0")

        link_el = ET.SubElement(robot, "link", name=name)
        inertial_el = ET.SubElement(link_el, "inertial")
        ET.SubElement(inertial_el, "origin", xyz=_fmt_vec(ine["com_m"]), rpy="0 0 0")
        ET.SubElement(inertial_el, "mass", value=f"{float(ine['mass_kg']):.6f}")
        ET.SubElement(
            inertial_el,
            "inertia",
            ixx=f"{float(ine['ixx']):.8e}",
            ixy=f"{float(ine['ixy']):.8e}",
            ixz=f"{float(ine['ixz']):.8e}",
            iyy=f"{float(ine['iyy']):.8e}",
            iyz=f"{float(ine['iyz']):.8e}",
            izz=f"{float(ine['izz']):.8e}",
        )

        vis_el = ET.SubElement(link_el, "visual", name=f"{name}_visual")
        ET.SubElement(vis_el, "origin", xyz="0 0 0", rpy="0 0 0")
        v_geom = ET.SubElement(vis_el, "geometry")
        vis_ext = "obj" if use_obj_visual else "stl"
        vis_file = (visual_dir / f"{name}.{vis_ext}").resolve()
        ET.SubElement(v_geom, "mesh", filename=f"file://{vis_file}")
        v_mat = ET.SubElement(vis_el, "material", name=f"mat_{name}")
        ET.SubElement(v_mat, "color", rgba=rgba)

        col_el = ET.SubElement(link_el, "collision", name=f"{name}_collision")
        ET.SubElement(col_el, "origin", xyz="0 0 0", rpy="0 0 0")
        c_geom = ET.SubElement(col_el, "geometry")
        col_file = (collision_dir / f"{name}_col.stl").resolve()
        ET.SubElement(c_geom, "mesh", filename=f"file://{col_file}")

    # Optional tool0 frame at EE tip
    tool_spec = spec.get("tool0")
    if tool_spec:
        ET.SubElement(robot, "link", name=tool_spec.get("name", "tool0"))

    for jspec in spec["joints"]:
        j_el = ET.SubElement(robot, "joint", name=jspec["name"], type=jspec.get("type", "revolute"))
        ET.SubElement(j_el, "parent", link=jspec["parent"])
        ET.SubElement(j_el, "child", link=jspec["child"])
        ET.SubElement(
            j_el,
            "origin",
            xyz=_fmt_vec(jspec.get("origin_xyz", [0.0, 0.0, 0.0])),
            rpy=_fmt_vec(jspec.get("origin_rpy", [0.0, 0.0, 0.0])),
        )
        if jspec.get("type", "revolute") != "fixed":
            ET.SubElement(j_el, "axis", xyz=_fmt_vec(jspec.get("axis", [0.0, 0.0, 1.0]), prec=4))
            ET.SubElement(
                j_el,
                "limit",
                lower=f"{float(jspec['lower']):.6f}",
                upper=f"{float(jspec['upper']):.6f}",
                effort=f"{float(jspec['effort']):.4f}",
                velocity=f"{float(jspec['velocity']):.4f}",
            )
            ET.SubElement(
                j_el,
                "dynamics",
                damping=f"{float(jspec.get('damping', 0.5)):.6f}",
                friction=f"{float(jspec.get('friction', 0.1)):.6f}",
            )

    if tool_spec:
        tj = ET.SubElement(robot, "joint", name=tool_spec.get("joint_name", "tool0_joint"), type="fixed")
        ET.SubElement(tj, "parent", link=tool_spec["parent"])
        ET.SubElement(tj, "child", link=tool_spec.get("name", "tool0"))
        ET.SubElement(
            tj,
            "origin",
            xyz=_fmt_vec(tool_spec.get("origin_xyz", [0.0, 0.0, 0.0])),
            rpy=_fmt_vec(tool_spec.get("origin_rpy", [0.0, 0.0, 0.0])),
        )

    _indent_xml(robot)
    return robot


def build_srdf(spec: dict[str, Any]) -> ET.Element:
    robot_name = spec["robot_name"]
    srdf = ET.Element("robot", name=robot_name)
    group_name = spec.get("moveit_group", "manipulator")
    base_link = spec["links"][0]["name"]
    tip_link = spec.get("tool0", {}).get("name", spec["links"][-1]["name"])

    grp = ET.SubElement(srdf, "group", name=group_name)
    ET.SubElement(grp, "chain", base_link=base_link, tip_link=tip_link)

    actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
    home_q = spec.get("home_q", [0.0] * len(actuated))
    gs_home = ET.SubElement(srdf, "group_state", name="home", group=group_name)
    for j, q in zip(actuated, home_q):
        ET.SubElement(gs_home, "joint", name=j["name"], value=f"{float(q):.6f}")

    ready_q = spec.get("ready_q", home_q)
    gs_ready = ET.SubElement(srdf, "group_state", name="ready", group=group_name)
    for j, q in zip(actuated, ready_q):
        ET.SubElement(gs_ready, "joint", name=j["name"], value=f"{float(q):.6f}")

    # Disable collisions ONLY for adjacent links (never blanket-disable non-adjacent links)
    for j in spec["joints"]:
        ET.SubElement(srdf, "disable_collisions", link1=j["parent"], link2=j["child"], reason="Adjacent")
    for pair in spec.get("extra_disabled_collisions", []):
        ET.SubElement(srdf, "disable_collisions", link1=pair[0], link2=pair[1], reason=pair[2] if len(pair) > 2 else "Never")

    _indent_xml(srdf)
    return srdf


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build REP-103 URDF + MoveIt 2 config from robot_spec.yaml")
    parser.add_argument("--spec", required=True)
    parser.add_argument("--inertials", required=True)
    parser.add_argument("--visual-dir", required=True)
    parser.add_argument("--collision-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--use-stl-visual", action="store_true")
    args = parser.parse_args(argv)

    spec = yaml.safe_load(Path(args.spec).read_text(encoding="utf-8"))
    inertials_data = json.loads(Path(args.inertials).read_text(encoding="utf-8"))
    inertials = inertials_data.get("inertials", inertials_data)

    out_dir = Path(args.out_dir)
    urdf_dir = out_dir / "urdf"
    moveit_dir = out_dir / "moveit"
    urdf_dir.mkdir(parents=True, exist_ok=True)
    moveit_dir.mkdir(parents=True, exist_ok=True)

    robot_name = spec["robot_name"]
    urdf_el = build_urdf(
        spec,
        inertials,
        Path(args.visual_dir),
        Path(args.collision_dir),
        use_obj_visual=not args.use_stl_visual,
    )
    urdf_path = urdf_dir / f"{robot_name}.urdf"
    ET.ElementTree(urdf_el).write(urdf_path, encoding="utf-8", xml_declaration=True)

    srdf_el = build_srdf(spec)
    srdf_path = moveit_dir / f"{robot_name}.srdf"
    ET.ElementTree(srdf_el).write(srdf_path, encoding="utf-8", xml_declaration=True)

    group_name = spec.get("moveit_group", "manipulator")
    kin_cfg = {
        group_name: {
            "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
            "kinematics_solver_search_resolution": 0.005,
            "kinematics_solver_timeout": 0.05,
            "kinematics_solver_attempts": 5,
        }
    }
    (moveit_dir / "kinematics.yaml").write_text(yaml.safe_dump(kin_cfg, sort_keys=False), encoding="utf-8")

    actuated = [j for j in spec["joints"] if j.get("type", "revolute") != "fixed"]
    jlim_cfg = {
        "default_velocity_scaling_factor": 0.5,
        "default_acceleration_scaling_factor": 0.5,
        "joint_limits": {
            j["name"]: {
                "has_velocity_limits": True,
                "max_velocity": float(j["velocity"]),
                "has_acceleration_limits": True,
                "max_acceleration": float(j.get("max_acceleration", 6.0)),
            }
            for j in actuated
        },
    }
    (moveit_dir / "joint_limits.yaml").write_text(yaml.safe_dump(jlim_cfg, sort_keys=False), encoding="utf-8")

    ompl_cfg = {
        "planning_plugins": ["ompl_interface/OMPLPlanner"],
        "request_adapters": [
            "default_planning_request_adapters/ResolveConstraintFrames",
            "default_planning_request_adapters/ValidateWorkspaceBounds",
            "default_planning_request_adapters/CheckStartStateBounds",
            "default_planning_request_adapters/CheckStartStateCollision",
        ],
        "response_adapters": [
            "default_planning_response_adapters/AddTimeOptimalParameterization",
            "default_planning_response_adapters/ValidateSolution",
            "default_planning_response_adapters/DisplayMotionPath",
        ],
        "planner_configs": {
            "RRTConnectkConfigDefault": {
                "type": "geometric::RRTConnect",
                "range": 0.0,
            }
        },
        group_name: {
            "planner_configs": ["RRTConnectkConfigDefault"],
            "longest_valid_segment_fraction": 0.01,
        },
    }
    (moveit_dir / "ompl_planning.yaml").write_text(yaml.safe_dump(ompl_cfg, sort_keys=False), encoding="utf-8")

    ctrl_cfg = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": [f"{group_name}_controller"],
            f"{group_name}_controller": {
                "type": "FollowJointTrajectory",
                "action_ns": "follow_joint_trajectory",
                "default": True,
                "joints": [j["name"] for j in actuated],
            },
        },
    }
    (moveit_dir / "moveit_controllers.yaml").write_text(yaml.safe_dump(ctrl_cfg, sort_keys=False), encoding="utf-8")

    urdf_xml = urdf_path.read_text(encoding="utf-8")
    srdf_xml = srdf_path.read_text(encoding="utf-8")
    rsp_params = {
        "robot_state_publisher": {
            "ros__parameters": {
                "use_sim_time": True,
                "robot_description": urdf_xml,
            }
        }
    }
    (moveit_dir / "rsp_params.yaml").write_text(yaml.safe_dump(rsp_params, sort_keys=False), encoding="utf-8")

    mg_params = {
        "move_group": {
            "ros__parameters": {
                "use_sim_time": False,
                "robot_description": urdf_xml,
                "robot_description_semantic": srdf_xml,
                "robot_description_kinematics": kin_cfg,
                "robot_description_planning": jlim_cfg,
                "planning_pipelines": ["ompl"],
                "default_planning_pipeline": "ompl",
                "ompl": ompl_cfg,
                "moveit_manage_controllers": True,
                "moveit_controller_manager": ctrl_cfg["moveit_controller_manager"],
                "moveit_simple_controller_manager": ctrl_cfg["moveit_simple_controller_manager"],
                "trajectory_execution": {
                    "allowed_execution_duration_scaling": 4.0,
                    "allowed_goal_duration_margin": 5.0,
                    "allowed_start_tolerance": 0.08,
                },
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
            }
        }
    }
    (moveit_dir / "move_group_params.yaml").write_text(yaml.safe_dump(mg_params, sort_keys=False), encoding="utf-8")

    print(
        json.dumps(
            {
                "ok": True,
                "urdf": str(urdf_path),
                "srdf": str(srdf_path),
                "moveit_dir": str(moveit_dir),
                "num_links": len(spec["links"]),
                "num_actuated_joints": len(actuated),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
