"""Brique de base d'un comportement. Aucune dépendance à ROS : un comportement se teste en Python pur.

Un comportement est décentralisé par construction : il ne reçoit que les capteurs de SON robot (`Sensors`) et
rend une commande (v, w). Les autres robots n'existent pour lui que comme des obstacles que l'anneau ToF voit.
"""
import math
import random


def wrap(angle):
    """Angle ramené dans ]-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class Sensors:
    """Ce que voit un robot à un instant donné.

    angles / ranges : un rayon de l'anneau ToF chacun (rad, repère du robot, + = vers la gauche ; m).
                      `inf` = rien dans la portée, 0.0 = obstacle plus près que la portée minimale.
    cliff           : True si le capteur de sol ne voit plus le sol (vide devant le robot).
    """

    def __init__(self, angles, ranges, cliff=False):
        self.angles = list(angles)
        self.ranges = list(ranges)
        self.cliff = cliff

    def sector(self, center_deg, half_width_deg):
        """Plus petite distance mesurée dans le secteur [centre ± demi-largeur] (degrés). inf si rien."""
        c = math.radians(center_deg)
        hw = math.radians(half_width_deg) + 1e-6
        return min((r for a, r in zip(self.angles, self.ranges) if abs(wrap(a - c)) <= hw), default=math.inf)


class Behavior:
    """Comportement individuel. Pour en ajouter un : sous-classe + `@register` (voir wiggle.py).

    NAME     : nom à donner au paramètre `behavior` du noeud
    DEFAULTS : paramètres réglables ; le noeud les déclare en paramètres ROS (même nom) avec ces valeurs par défaut
    """

    NAME = ""
    DEFAULTS = {}

    def __init__(self, params=None, rng=None):
        self.p = {**self.DEFAULTS, **(params or {})}
        self.rng = rng or random.Random()
        self.state = ""  # texte libre, publié sur `behavior/state` pour le debug

    def update(self, sensors, dt):
        """Appelé à `rate` Hz. Rend (v, w) : m/s vers l'avant, rad/s vers la gauche."""
        raise NotImplementedError
