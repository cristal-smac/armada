"""Wiggle : avance tranquillement en se tortillant au hasard, évite tout ce que l'anneau ToF voit.

    CRUISE : avance, ralentit près d'un obstacle, petite dérive de cap aléatoire (le « wiggle »), s'écarte d'un mur
             qu'il longe de trop près
    TURN   : obstacle devant (mur, objet, autre robot) ou vide -> pivote sur place du côté le plus dégagé, puis un
             angle supplémentaire aléatoire une fois le passage libre (sinon tous les robots repartent pareil)

Les autres robots ne sont pas traités à part : ce sont des obstacles comme les autres pour les 8 rayons ToF.
"""
import math

from . import register
from .base import Behavior


@register
class Wiggle(Behavior):
    NAME = "wiggle"
    DEFAULTS = {
        "cruise_speed": 0.10,      # m/s
        "wiggle_rate": 0.6,        # rad/s max de la dérive de cap aléatoire
        "wiggle_period_min": 0.6,  # s entre deux changements de cible de dérive
        "wiggle_period_max": 2.0,
        "turn_rate": 1.2,          # rad/s du pivot d'évitement
        "obstacle_dist": 0.22,     # m : en dessous, devant -> on pivote
        "clear_dist": 0.35,        # m : devant libre au-delà (hystérésis)
        "slow_dist": 0.50,         # m : on ralentit entre slow_dist et obstacle_dist
        "side_dist": 0.30,         # m : en dessous, sur un côté -> on s'écarte
        "back_dist": 0.10,         # m : obstacle devant plus près que ça -> on recule en pivotant
        "back_speed": 0.05,        # m/s
        "extra_turn_min": 0.2,     # rad de pivot en plus une fois le passage libre
        "extra_turn_max": 1.0,
        "stuck_timeout": 4.0,      # s de pivot sans issue -> on change de sens
    }

    CRUISE, TURN = "cruise", "turn"

    def __init__(self, params=None, rng=None):
        super().__init__(params, rng)
        self.state = self.CRUISE
        self._wig_target = 0.0
        self._wig = 0.0
        self._wig_timer = 0.0
        self._dir = 1.0       # sens du pivot : +1 gauche, -1 droite
        self._extra = 0.0     # rad de pivot restant à faire une fois le passage libre
        self._turn_time = 0.0

    def update(self, s, dt):
        p = self.p
        front = s.sector(0, 45)          # F, FL, FR
        left = s.sector(67.5, 45)        # FL, L
        right = s.sector(-67.5, 45)      # FR, R

        if self.state == self.CRUISE and (s.cliff or front < p["obstacle_dist"]):
            self._start_turn(left, right)

        if self.state == self.TURN:
            return self._turn(s, front, dt)
        return self._cruise(front, left, right, dt)

    # -- états ----------------------------------------------------------------------------------------------

    def _start_turn(self, left, right):
        self.state = self.TURN
        self._turn_time = 0.0
        self._extra = self.rng.uniform(self.p["extra_turn_min"], self.p["extra_turn_max"])
        if abs(left - right) < 0.02 or (math.isinf(left) and math.isinf(right)):
            self._dir = self.rng.choice((-1.0, 1.0))
        else:
            self._dir = 1.0 if left > right else -1.0   # vers le côté le plus dégagé

    def _turn(self, s, front, dt):
        p = self.p
        self._turn_time += dt
        if self._turn_time > p["stuck_timeout"]:
            self._dir = -self._dir
            self._turn_time = 0.0

        w = self._dir * p["turn_rate"]
        v = 0.0
        # collé à l'obstacle (ou au bord) : on recule un peu pour pouvoir pivoter, si derrière est libre
        if (s.cliff or front < p["back_dist"]) and s.sector(180, 45) > p["back_dist"] + 0.05:
            v = -p["back_speed"]

        if s.cliff or front < p["clear_dist"]:
            self._extra = self.rng.uniform(p["extra_turn_min"], p["extra_turn_max"])
        else:
            self._extra -= abs(w) * dt
            if self._extra <= 0.0:
                self.state = self.CRUISE
        return v, w

    def _cruise(self, front, left, right, dt):
        p = self.p
        # dérive de cap aléatoire, lissée
        self._wig_timer -= dt
        if self._wig_timer <= 0.0:
            self._wig_target = self.rng.uniform(-p["wiggle_rate"], p["wiggle_rate"])
            self._wig_timer = self.rng.uniform(p["wiggle_period_min"], p["wiggle_period_max"])
        self._wig += (self._wig_target - self._wig) * min(1.0, dt / 0.3)

        # s'écarte du côté le plus proche (mur longé, robot qui arrive de biais)
        push = self._closeness(left) - self._closeness(right)   # > 0 : obstacle à gauche -> tourner à droite
        w = self._wig - push * p["turn_rate"]

        k = (front - p["obstacle_dist"]) / (p["slow_dist"] - p["obstacle_dist"])
        v = p["cruise_speed"] * max(0.35, min(1.0, k))
        return v, w

    def _closeness(self, dist):
        """0 loin (>= side_dist) -> 1 contre le robot."""
        return max(0.0, min(1.0, (self.p["side_dist"] - dist) / self.p["side_dist"]))
