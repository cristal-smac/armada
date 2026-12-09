"""Noeud de comportement : UN par robot, dans le namespace du robot.

    ros2 run armada_swarm behavior_node --ros-args -r __ns:=/armada1 -p behavior:=wiggle

Décentralisé : il lit uniquement les topics de son robot (scan, floor/range) et publie son cmd_vel. Aucun lien avec
les autres noeuds ; même noeud pour le robot réel et pour la simulation.

    scan         sensor_msgs/LaserScan   anneau de 8 ToF
    floor/range  sensor_msgs/Range       capteur de sol (optionnel : vide = inf ou trop loin)
    cmd_vel      geometry_msgs/Twist     publié à `rate` Hz (le robot s'arrête après 0.4 s sans commande)
    behavior/state  std_msgs/String      état interne du comportement (debug)
"""
import math
import random
import zlib

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

from .behaviors import BEHAVIORS, Sensors


class BehaviorNode(Node):
    def __init__(self):
        super().__init__("behavior")
        self.declare_parameter("behavior", "wiggle")
        self.declare_parameter("rate", 10.0)           # Hz, bien au-dessus de 1 / 0.4 s
        self.declare_parameter("seed", -1)             # -1 : dérivée du namespace -> chaque robot son hasard
        self.declare_parameter("use_floor", True)      # exploiter floor/range pour détecter un vide
        self.declare_parameter("floor_max_range", 0.15)  # m : au-delà (ou inf) le sol n'est plus là
        self.declare_parameter("sensor_timeout", 0.5)  # s sans scan -> le robot s'arrête

        name = self.get_parameter("behavior").value
        if name not in BEHAVIORS:
            raise RuntimeError(f"comportement '{name}' inconnu ; disponibles : {', '.join(sorted(BEHAVIORS))}")
        cls = BEHAVIORS[name]
        for key, default in cls.DEFAULTS.items():
            self.declare_parameter(key, default)
        params = {key: self.get_parameter(key).value for key in cls.DEFAULTS}

        seed = self.get_parameter("seed").value
        if seed < 0:
            seed = zlib.crc32(self.get_namespace().encode())
        self._behavior = cls(params, random.Random(seed))

        self._use_floor = self.get_parameter("use_floor").value
        self._floor_max = self.get_parameter("floor_max_range").value
        self._timeout = self.get_parameter("sensor_timeout").value

        self._scan = None
        self._scan_time = None
        self._floor = None
        self._floor_time = None
        self._last_tick = None

        self._cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self._state_pub = self.create_publisher(String, "behavior/state", 10)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Range, "floor/range", self._on_floor, qos_profile_sensor_data)
        self.create_timer(1.0 / self.get_parameter("rate").value, self._tick)
        self.get_logger().info(f"comportement '{name}' dans {self.get_namespace()} (seed {seed})")

    def _on_scan(self, msg):
        self._scan, self._scan_time = msg, self.get_clock().now()

    def _on_floor(self, msg):
        self._floor, self._floor_time = msg, self.get_clock().now()

    def _age(self, stamp):
        return math.inf if stamp is None else (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _sensors(self):
        scan = self._scan
        angles = [scan.angle_min + i * scan.angle_increment for i in range(len(scan.ranges))]
        ranges = []
        for r in scan.ranges:
            if math.isnan(r) or r > scan.range_max:
                r = math.inf           # pas de mesure / hors portée : rien
            elif r < scan.range_min:
                r = 0.0                # plus près que la portée minimale : tout contre nous
            ranges.append(float(r))

        cliff = False
        if self._use_floor and self._age(self._floor_time) < self._timeout:
            f = self._floor.range
            cliff = math.isnan(f) or f > self._floor_max   # inf compris
        return Sensors(angles, ranges, cliff)

    def _tick(self):
        now = self.get_clock().now()
        dt = 0.0 if self._last_tick is None else (now - self._last_tick).nanoseconds * 1e-9
        self._last_tick = now

        cmd = Twist()
        if self._scan is not None and self._age(self._scan_time) < self._timeout:
            v, w = self._behavior.update(self._sensors(), dt)
            cmd.linear.x, cmd.angular.z = float(v), float(w)
        # sinon : commande nulle (capteurs perdus -> on ne roule pas à l'aveugle)
        self._cmd_pub.publish(cmd)
        self._state_pub.publish(String(data=self._behavior.state))


def main():
    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
