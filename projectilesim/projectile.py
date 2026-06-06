"""Projectile dynamics with quadratic (high-speed) air drag.

The drag force on a body moving fast through air is

    F_drag = 0.5 * rho * Cd * A * |v|^2,   opposing the velocity vector.

That makes the equations of motion nonlinear, so there is no neat parabola to
solve -- we integrate them numerically with a fixed-step RK4 integrator, which
is accurate enough to compare cleanly against the drag-free analytic solution.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

GRAVITY = 9.81  # m/s^2


@dataclass
class ProjectileParams:
    """Physical properties of the projectile and the air around it.

    Defaults describe a regulation baseball. The drag term scales with
    `rho * Cd * area / mass`, so a light, fat object (a ping-pong ball, a VEX
    foam ball) feels drag far more strongly than a dense one.
    """

    mass: float = 0.145          # kg
    diameter: float = 0.074      # m
    drag_coef: float = 0.30      # dimensionless (Cd)
    air_density: float = 1.225   # kg/m^3 (sea level, 15 C)

    @property
    def area(self) -> float:
        """Cross-sectional (frontal) area, m^2."""
        return np.pi * (self.diameter / 2.0) ** 2

    @property
    def k(self) -> float:
        """Lumped drag constant so that drag accel = (k/m) * |v|^2."""
        return 0.5 * self.air_density * self.drag_coef * self.area


@dataclass
class FlightStats:
    """Summary numbers for a single shot."""

    range_m: float            # horizontal distance at landing
    apex_m: float             # maximum height reached
    time_of_flight_s: float   # time from launch to landing
    impact_speed_ms: float    # speed at the moment of landing


def _acceleration(vel: np.ndarray, p: ProjectileParams, with_drag: bool) -> np.ndarray:
    """Acceleration vector for a given velocity."""
    accel = np.array([0.0, -GRAVITY])
    if with_drag:
        speed = np.hypot(*vel)
        if speed > 0.0:
            accel = accel - (p.k / p.mass) * speed * vel
    return accel


def simulate_states(
    speed: float,
    angle_deg: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    dt: float = 0.001,
    launch_height: float = 0.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Integrate a single shot until it returns to ground level (y = 0).

    This is the full-state version: it returns time, position and velocity so
    callers can compute any flight statistic. `simulate()` wraps it when only
    positions are needed.

    Returns:
        (t, pos, vel): arrays of shape (N,), (N, 2), (N, 2). The final sample is
        interpolated to land exactly on y = 0.
    """
    p = params or ProjectileParams()
    angle = np.radians(angle_deg)

    pos = np.array([0.0, launch_height])
    vel = np.array([speed * np.cos(angle), speed * np.sin(angle)])

    times = [0.0]
    positions = [pos.copy()]
    velocities = [vel.copy()]
    t = 0.0

    def deriv(state):
        return np.concatenate([state[2:], _acceleration(state[2:], p, with_drag)])

    while True:
        state = np.concatenate([pos, vel])
        k1 = deriv(state)
        k2 = deriv(state + 0.5 * dt * k1)
        k3 = deriv(state + 0.5 * dt * k2)
        k4 = deriv(state + dt * k3)
        state = state + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

        prev_pos, prev_vel = pos, vel
        pos, vel = state[:2], state[2:]
        t += dt

        if pos[1] <= 0.0:
            # Linear-interpolate the exact ground crossing for a clean landing.
            frac = prev_pos[1] / (prev_pos[1] - pos[1])
            times.append(t - dt + frac * dt)
            positions.append(prev_pos + frac * (pos - prev_pos))
            velocities.append(prev_vel + frac * (vel - prev_vel))
            break

        times.append(t)
        positions.append(pos.copy())
        velocities.append(vel.copy())

    return np.asarray(times), np.asarray(positions), np.asarray(velocities)


def simulate(
    speed: float,
    angle_deg: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    dt: float = 0.001,
    launch_height: float = 0.0,
) -> np.ndarray:
    """Integrate a shot and return only the (N, 2) array of [x, y] positions."""
    _, pos, _ = simulate_states(speed, angle_deg, params, with_drag=with_drag,
                                dt=dt, launch_height=launch_height)
    return pos


def landing_range(
    speed: float,
    angle_deg: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    launch_height: float = 0.0,
) -> float:
    """Horizontal distance where the projectile lands (meters)."""
    return float(simulate(speed, angle_deg, params,
                          with_drag=with_drag, launch_height=launch_height)[-1, 0])


def flight_stats(
    speed: float,
    angle_deg: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    launch_height: float = 0.0,
) -> FlightStats:
    """Compute range, apex, time of flight and impact speed for a shot."""
    t, pos, vel = simulate_states(speed, angle_deg, params,
                                  with_drag=with_drag, launch_height=launch_height)
    return FlightStats(
        range_m=float(pos[-1, 0]),
        apex_m=float(pos[:, 1].max()),
        time_of_flight_s=float(t[-1]),
        impact_speed_ms=float(np.hypot(*vel[-1])),
    )
