# armada_swarm

Decentralised swarm control for ARMADA: **one behaviour node per robot**. Each node only reads the sensors of its own
robot (ToF ring, floor sensor) and publishes its own `cmd_vel`. No node talks to another one: other robots are just
obstacles seen by the ToF ring. Same node for the simulation and for the real robots, since both expose the
[same interface](../armada_ros/README.md#the-interface).

## Behaviours

| Name     | What it does                                                                                                                                                                       |
| -------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `wiggle` | Moves slowly forward with small random heading drifts. Wall, object, other robot or void ahead: turns on the spot towards the freer side, then a random extra angle, then goes on. |

`wiggle` parameters (all ROS parameters of the node, defaults in [wiggle.py](armada_swarm/behaviors/wiggle.py)):
`cruise_speed` 0.10 m/s, `wiggle_rate` 0.6 rad/s, `turn_rate` 1.2 rad/s, `obstacle_dist` 0.22 m (turn), `clear_dist` 0.35 m
(go again), `slow_dist` 0.50 m, `side_dist` 0.30 m (move away from a wall that is being followed too closely)...

## Launch

Simulation, 10 robots on a 3 m x 3 m ground with 4 walls (needs [armada_simulation](../armada_simulation/README.md)):

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-up-to armada_swarm && source install/setup.bash
ros2 launch armada_swarm swarm_sim.launch.py                    # 10 robots, wiggle
ros2 launch armada_swarm swarm_sim.launch.py n:=6 gui:=false
ros2 launch armada_swarm swarm_sim.launch.py seed:=3            # other random start headings
```

Only the behaviour nodes, on robots that already exist (real ones with `armada_ros real.launch.py`, or a running
simulation):

```bash
ros2 launch armada_swarm behavior.launch.py robots:=armada1,armada2,armada3 behavior:=wiggle
ros2 launch armada_swarm behavior.launch.py robots:=armada1 use_sim_time:=true
```

A single node, with parameters: `ros2 run armada_swarm behavior_node --ros-args -r __ns:=/armada1 -p behavior:=wiggle -p cruise_speed:=0.15`.
Debug: `ros2 topic echo /armada1/behavior/state` (`cruise` / `turn`).

## Safety rules

- no scan for 0.5 s: the node publishes a zero command (the robot never drives blind);
- `floor/range` is used as a cliff sensor (`inf` or above `floor_max_range` = 0.15 m means no floor): the robot backs up
  and turns. Disable with `-p use_floor:=false`. The simulated ground has no void, so this is only exercised on a real
  table edge.

## Add a behaviour

1. a file in `armada_swarm/behaviors/`, a subclass of `Behavior` with `NAME`, `DEFAULTS` and `update(sensors, dt) -> (v, w)`, decorated with `@register`;
2. an import in `behaviors/__init__.py`;
3. `behavior:=<NAME>` on the launch files. The keys of `DEFAULTS` become ROS parameters automatically.

`Sensors.sector(center_deg, half_width_deg)` gives the closest distance in a sector (0° = front, + = left).
Behaviours do not depend on ROS.

## Test without ROS or Gazebo

A 2D mock-up (round robots, 8 beams, 5 Hz scan, 60 rpm wheel limit) checks the avoidance logic:

```bash
cd armada_ros/armada_swarm && python -m unittest discover -s test -t . -v
```

## Contents

|                                               |                                                               |
| --------------------------------------------- | ------------------------------------------------------------- |
| `armada_swarm/behavior_node.py`               | ROS node: sensors → behaviour → `cmd_vel`                     |
| `armada_swarm/behaviors/`                     | `base.py` (interface), `wiggle.py`, registry in `__init__.py` |
| `launch/behavior.launch.py`                   | one node per robot name                                       |
| `launch/swarm_sim.launch.py`                  | Gazebo + N robots on a grid + their nodes                     |
| `test/test_wiggle_minisim.py`                 | pure Python tests                                             |
| `../armada_simulation/worlds/swarm_arena.sdf` | the 4-wall ground                                             |
