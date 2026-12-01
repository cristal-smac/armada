"""Registre des comportements : `behavior:=<nom>` sur le noeud."""
from .base import Behavior, Sensors

BEHAVIORS = {}


def register(cls):
    BEHAVIORS[cls.NAME] = cls
    return cls


from . import wiggle  # noqa: E402,F401  (s'enregistre lui-même)

__all__ = ["Behavior", "Sensors", "BEHAVIORS", "register"]
