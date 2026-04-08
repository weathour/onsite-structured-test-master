"""Planner output model."""

from dataclasses import dataclass


@dataclass
class ControlCommand:
    acceleration: float
    wheel_angle: float
    speed: float
    light: int = 0
    gear: int = 3
