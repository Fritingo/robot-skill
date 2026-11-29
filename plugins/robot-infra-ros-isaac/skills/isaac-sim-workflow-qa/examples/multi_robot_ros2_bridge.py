"""Fleet OmniGraph ROS 2 bridge factory for Isaac Sim 6.x (Kit 110), namespaced per robot.

Import or send this module AFTER SimulationApp (or the live python_server) is running; it creates
play-gated graphs only. Example through the loopback client (state persists between calls):

    python3 isaac_remote_client.py eval --file multi_robot_ros2_bridge.py
    python3 isaac_remote_client.py eval --code "setup_fleet([('carter1', '/World/Carter1')])"
    python3 isaac_remote_client.py sim-control --action play

Topics per robot <name> (after play): /<name>/odom, /<name>/joint_states, /<name>/tf,
subscribe /<name>/cmd_vel; one shared /clock. Keep frame prefixes, namespaces and Nav2 config aligned.

NOT RUN in the authoring environment. OmniGraph attribute names below follow the Isaac Sim 6 ROS 2
bridge nodes but must be confirmed in a live session: og.Controller.edit raises on an unknown
attribute, so run it once on a small stage and read the error before scaling to a fleet.
"""
import omni.graph.core as og

KEYS = og.Controller.Keys


def create_shared_clock(graph_path="/World/ROS2Clock"):
    """One /clock for the whole fleet."""
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            KEYS.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            KEYS.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ],
            KEYS.SET_VALUES: [("PublishClock.inputs:topicName", "/clock")],
        },
    )
    return graph_path


def create_ros2_bridge_for_robot(robot_name, robot_prim_path, chassis_prim_path=None,
                                 publish_joint_states=True, graph_root="/World/ROS2"):
    """Odometry, TF, optional joint states and a cmd_vel subscriber under the /<robot_name> namespace."""
    chassis = chassis_prim_path or robot_prim_path
    graph_path = f"{graph_root}/{robot_name}"
    nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("ComputeOdom", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("PublishOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
        ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
        ("SubscribeCmdVel", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
    ]
    connect = [
        ("OnPlaybackTick.outputs:tick", "ComputeOdom.inputs:execIn"),
        ("ComputeOdom.outputs:execOut", "PublishOdom.inputs:execIn"),
        ("ComputeOdom.outputs:position", "PublishOdom.inputs:position"),
        ("ComputeOdom.outputs:orientation", "PublishOdom.inputs:orientation"),
        ("ComputeOdom.outputs:linearVelocity", "PublishOdom.inputs:linearVelocity"),
        ("ComputeOdom.outputs:angularVelocity", "PublishOdom.inputs:angularVelocity"),
        ("ReadSimTime.outputs:simulationTime", "PublishOdom.inputs:timeStamp"),
        ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
        ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
        ("OnPlaybackTick.outputs:tick", "SubscribeCmdVel.inputs:execIn"),
    ]
    values = [
        ("ComputeOdom.inputs:chassisPrim", chassis),
        ("PublishOdom.inputs:topicName", "odom"),
        ("PublishOdom.inputs:nodeNamespace", robot_name),
        ("PublishOdom.inputs:odomFrameId", f"{robot_name}/odom"),
        ("PublishOdom.inputs:chassisFrameId", f"{robot_name}/base_link"),
        ("PublishTF.inputs:topicName", "tf"),
        ("PublishTF.inputs:parentPrim", robot_prim_path),
        ("SubscribeCmdVel.inputs:topicName", "cmd_vel"),
        ("SubscribeCmdVel.inputs:nodeNamespace", robot_name),
    ]
    if publish_joint_states:
        nodes.append(("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"))
        connect += [
            ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
            ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
        ]
        values += [
            ("PublishJointState.inputs:targetPrim", robot_prim_path),
            ("PublishJointState.inputs:topicName", "joint_states"),
            ("PublishJointState.inputs:nodeNamespace", robot_name),
        ]
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {KEYS.CREATE_NODES: nodes, KEYS.CONNECT: connect, KEYS.SET_VALUES: values},
    )
    return graph_path


def setup_fleet(robots, publish_joint_states=True):
    """robots: iterable of (name, prim_path). Creates the shared clock then one graph per robot.

    Call while the timeline is stopped, then play so every robot starts publishing together.
    Mobile robots need >= 2 m spacing; articulated arms >= 1.5x reach.
    """
    paths = [create_shared_clock()]
    for name, prim_path in robots:
        paths.append(create_ros2_bridge_for_robot(name, prim_path, publish_joint_states=publish_joint_states))
    return paths
