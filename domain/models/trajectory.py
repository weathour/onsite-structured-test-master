"""Trajectory data structures."""

from dataclasses import dataclass


@dataclass
class TrajectoryPoint:
    longitude: float
    latitude: float
    course_angle: float
    speed: float
    site_type: int = 2
