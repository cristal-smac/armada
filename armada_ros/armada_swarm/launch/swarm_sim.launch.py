"""Swarm dans Gazebo : N robots posés en grille dans le terrain à 4 murs, chacun avec son noeud de comportement.

    ros2 launch armada_swarm swarm_sim.launch.py                       # 10 robots, comportement wiggle
    ros2 launch armada_swarm swarm_sim.launch.py n:=6 gui:=false
    ros2 launch armada_swarm swarm_sim.launch.py behavior:=wiggle seed:=3   # autre tirage des cap de départ

Robots : armada1 ... armadaN. Le terrain est armada_simulation/worlds/swarm_arena.sdf (intérieur 3 m x 3 m).
"""
import math
import random

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

HALF = 1.5     # demi-côté de l'intérieur du terrain (m), voir swarm_arena.sdf
MARGIN = 0.35  # écart robots / murs au départ


def _grid(n, seed):
    """n robots en grille régulière, cap de départ aléatoire (reproductible avec `seed`)."""
    rng = random.Random(seed)
    cols = math.ceil(math.sqrt(n))
    rows = math.ceil(n / cols)
    span = 2 * (HALF - MARGIN)
    sx, sy = span / max(cols - 1, 1), span / max(rows - 1, 1)
    robots = []
    for i in range(n):
        x = -(HALF - MARGIN) + (i % cols) * sx
        y = -(HALF - MARGIN) + (i // cols) * sy
        yaw = rng.uniform(-math.pi, math.pi)
        robots.append(f"armada{i + 1}:{x:.3f}:{y:.3f}:{yaw:.3f}")
    return robots


def _launch(context):
    n = int(LaunchConfiguration("n").perform(context))
    seed = int(LaunchConfiguration("seed").perform(context))
    if not 1 <= n <= 30:
        raise RuntimeError("n doit être entre 1 et 30")
    robots = _grid(n, seed)
    names = ",".join(r.split(":")[0] for r in robots)

    simulation = PathJoinSubstitution([FindPackageShare("armada_simulation"), "launch", "simulation.launch.py"])
    behavior = PathJoinSubstitution([FindPackageShare("armada_swarm"), "launch", "behavior.launch.py"])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation),
            launch_arguments={
                "robots": ",".join(robots),
                "world": PathJoinSubstitution([FindPackageShare("armada_simulation"), "worlds", "swarm_arena.sdf"]),
                "gui": LaunchConfiguration("gui"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(behavior),
            launch_arguments={
                "robots": names,
                "behavior": LaunchConfiguration("behavior"),
                "use_sim_time": "true",
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("n", default_value="10", description="nombre de robots"),
            DeclareLaunchArgument("behavior", default_value="wiggle"),
            DeclareLaunchArgument("seed", default_value="0", description="tirage des caps de départ"),
            DeclareLaunchArgument("gui", default_value="true", description="false = sans fenêtre"),
            OpaqueFunction(function=_launch),
        ]
    )
