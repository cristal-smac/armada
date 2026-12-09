"""Un noeud de comportement par robot, dans le namespace du robot. Marche tel quel pour le robot réel ou simulé.

    ros2 launch armada_swarm behavior.launch.py robots:=armada1,armada2,armada3 behavior:=wiggle
    ros2 launch armada_swarm behavior.launch.py robots:=armada1 use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    names = [n.strip() for n in LaunchConfiguration("robots").perform(context).split(",") if n.strip()]
    behavior = LaunchConfiguration("behavior").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    return [
        Node(
            package="armada_swarm",
            executable="behavior_node",
            namespace=name,
            parameters=[{"behavior": behavior, "use_sim_time": use_sim_time}],
            output="screen",
        )
        for name in names
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robots", default_value="armada1,armada2", description="noms (namespaces), séparés par des virgules"),
            DeclareLaunchArgument("behavior", default_value="wiggle"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_nodes),
        ]
    )
