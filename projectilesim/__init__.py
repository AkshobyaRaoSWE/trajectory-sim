"""Projectile trajectory simulation with quadratic air drag."""

from .projectile import (
    FlightStats,
    ProjectileParams,
    flight_stats,
    landing_range,
    simulate,
    simulate_states,
)
from .solver import max_range_angle, solve_launch_angle

__all__ = [
    "ProjectileParams",
    "FlightStats",
    "simulate",
    "simulate_states",
    "landing_range",
    "flight_stats",
    "solve_launch_angle",
    "max_range_angle",
]
