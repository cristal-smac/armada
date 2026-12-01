"""Test du comportement wiggle dans un mini-simulateur 2D (Python pur, sans ROS ni Gazebo) :

    python -m unittest discover -s armada_swarm/test -v

Modèle : robots ronds, unicycle, anneau de 8 rayons (0.04-1.2 m, mise à jour à 5 Hz comme dans Gazebo),
commande à 10 Hz, murs carrés. Les autres robots sont vus par les rayons comme des cercles.
Ce test dit si la LOGIQUE d'évitement tient ; il ne remplace pas la simulation Gazebo (contacts, inertie).
"""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from armada_swarm.behaviors import BEHAVIORS, Sensors  # noqa: E402

ROBOT_R = 0.075      # m, rayon englobant du robot autour du centre de l'anneau
RANGE_MIN, RANGE_MAX = 0.04, 1.2
ANGLES = [i * math.pi / 4 for i in range(8)]
SCAN_DT, CMD_DT, SIM_DT = 0.2, 0.1, 0.02
MAX_V = 0.243


def _ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return math.inf
    t = -b - math.sqrt(disc)
    return t if t >= 0 else (0.0 if c < 0 else math.inf)


class Robot:
    def __init__(self, x, y, yaw, behavior):
        self.x, self.y, self.yaw, self.b = x, y, yaw, behavior
        self.v = self.w = 0.0
        self.sensors = None


class Arena:
    def __init__(self, n, half=1.5, seed=1, name="wiggle"):
        self.half = half
        rng = random.Random(seed)
        cols = math.ceil(math.sqrt(n))
        rows = math.ceil(n / cols)
        step_x = (2 * (half - 0.35)) / max(cols - 1, 1)
        step_y = (2 * (half - 0.35)) / max(rows - 1, 1)
        self.robots = []
        for i in range(n):
            x = -(half - 0.35) + (i % cols) * step_x
            y = -(half - 0.35) + (i // cols) * step_y
            beh = BEHAVIORS[name]({}, random.Random(rng.random()))
            self.robots.append(Robot(x, y, rng.uniform(-math.pi, math.pi), beh))
        self.wall_hits = self.robot_hits = 0
        self._in_contact = set()
        self.min_wall = math.inf

    def _scan(self, me):
        ranges = []
        for a in ANGLES:
            ang = me.yaw + a
            dx, dy = math.cos(ang), math.sin(ang)
            best = math.inf
            for sign_axis, d, o in ((0, dx, me.x), (1, dy, me.y)):
                if abs(d) > 1e-9:
                    for wall in (-self.half, self.half):
                        t = (wall - o) / d
                        if t >= 0:
                            best = min(best, t)
            for other in self.robots:
                if other is not me:
                    best = min(best, _ray_circle(me.x, me.y, dx, dy, other.x, other.y, ROBOT_R))
            ranges.append(0.0 if best < RANGE_MIN else (math.inf if best > RANGE_MAX else best))
        return Sensors(ANGLES, ranges)

    def run(self, duration):
        t = next_scan = next_cmd = 0.0
        while t < duration:
            if t >= next_scan:
                for r in self.robots:
                    r.sensors = self._scan(r)
                next_scan += SCAN_DT
            if t >= next_cmd:
                for r in self.robots:
                    r.v, r.w = r.b.update(r.sensors, CMD_DT)
                    # limite par roue du firmware (60 rpm), sur robot_width 0.0925
                    vl = max(-MAX_V, min(MAX_V, r.v - r.w * 0.04625))
                    vr = max(-MAX_V, min(MAX_V, r.v + r.w * 0.04625))
                    r.v, r.w = (vl + vr) / 2, (vr - vl) / 0.0925
                next_cmd += CMD_DT
            for r in self.robots:
                r.yaw += r.w * SIM_DT
                nx = r.x + r.v * math.cos(r.yaw) * SIM_DT
                ny = r.y + r.v * math.sin(r.yaw) * SIM_DT
                r.x, r.y = nx, ny
            self._check_contacts()
            t += SIM_DT

    def _check_contacts(self):
        for i, r in enumerate(self.robots):
            gap = self.half - max(abs(r.x), abs(r.y)) - ROBOT_R
            self.min_wall = min(self.min_wall, gap)
            key = ("wall", i)
            if gap < 0 and key not in self._in_contact:
                self.wall_hits += 1
                self._in_contact.add(key)
            elif gap >= 0:
                self._in_contact.discard(key)
            for j in range(i + 1, len(self.robots)):
                o = self.robots[j]
                key = ("robot", i, j)
                touching = math.hypot(r.x - o.x, r.y - o.y) < 2 * ROBOT_R
                if touching and key not in self._in_contact:
                    self.robot_hits += 1
                    self._in_contact.add(key)
                elif not touching:
                    self._in_contact.discard(key)


class WiggleMiniSim(unittest.TestCase):
    def test_single_robot_never_hits_walls(self):
        for seed in range(5):
            arena = Arena(1, seed=seed)
            arena.run(120)
            self.assertEqual(arena.wall_hits, 0, f"seed {seed}: contacts murs, marge min {arena.min_wall:.3f} m")

    def test_ten_robots(self):
        total_wall = total_robot = 0
        for seed in range(3):
            arena = Arena(10, seed=seed)
            arena.run(120)
            total_wall += arena.wall_hits
            total_robot += arena.robot_hits
            print(f"\n  seed {seed}: murs {arena.wall_hits}, robots {arena.robot_hits}, marge mur min {arena.min_wall:.3f} m")
        self.assertEqual(total_wall, 0)
        self.assertEqual(total_robot, 0)

    def test_cliff_makes_robot_turn_and_back_off(self):
        beh = BEHAVIORS["wiggle"]({}, random.Random(0))
        free = Sensors(ANGLES, [math.inf] * 8, cliff=True)
        v, w = beh.update(free, 0.1)
        self.assertEqual(beh.state, "turn")
        self.assertEqual(v, -beh.p["back_speed"])
        self.assertNotEqual(w, 0.0)

    def test_robot_moves_and_wiggles_when_free(self):
        beh = BEHAVIORS["wiggle"]({}, random.Random(0))
        free = Sensors(ANGLES, [math.inf] * 8)
        outs = [beh.update(free, 0.1) for _ in range(100)]
        self.assertTrue(all(abs(v - beh.p["cruise_speed"]) < 1e-9 for v, _ in outs))
        self.assertGreater(max(w for _, w in outs) - min(w for _, w in outs), 0.2)


if __name__ == "__main__":
    unittest.main()
