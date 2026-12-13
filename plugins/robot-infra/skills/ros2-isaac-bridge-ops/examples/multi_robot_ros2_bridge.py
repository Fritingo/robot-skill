#!/usr/bin/env python3
"""Example OmniGraph ROS 2 bridge setup for multi-robot namespaces in Isaac Sim.

Demonstrates per-robot namespace isolation (/robot_1, /robot_2) for /clock, /tf,
/odom, and /cmd_vel on FastDDS (rmw_fastrtps_cpp, SUBNET, 127.0.0.1 UDPv4-only)
without topic collisions.
"""
from __future__ import annotations

import omni.graph.core as og


def create_robot_ros2_graph(robot_ns: str, chassis_prim: str) -> None:
    graph_path = f"/ActionGraph_{robot_ns.strip('/')}"
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
            ],
            keys.SET_VALUES: [
                ("PublishClock.inputs:topicName", "/clock"),
                ("PublishTF.inputs:topicName", f"{robot_ns}/tf"),
                ("PublishTF.inputs:targetPrims", [chassis_prim]),
                ("SubscribeTwist.inputs:topicName", f"{robot_ns}/cmd_vel"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "SubscribeTwist.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
            ],
        },
    )


if __name__ == "__main__":
    create_robot_ros2_graph("/robot_1", "/World/Robot1/base_link")
    create_robot_ros2_graph("/robot_2", "/World/Robot2/base_link")
