"""Inverse problems: best launch angle, and the angle that hits a target.

Neither has a closed-form answer once air drag is in play, so both are solved
numerically:

  * `max_range_angle`  - golden-section search for the angle of maximum range.
    Without drag this is the textbook 45 deg; with drag it shifts lower.
  * `solve_launch_angle` - bisection for the low arc that lands on a target.
    Range increases monotonically from 0 up to the max-range angle, so bracketing
    the search there (not a blind 45 deg) keeps the bisection valid even when the
    optimum is well below 45.
"""

from __future__ import annotations

from .projectile import ProjectileParams, landing_range

# (sqrt(5) - 1) / 2, the golden ratio's reciprocal.
_INV_PHI = 0.6180339887498949


def max_range_angle(
    speed: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    launch_height: float = 0.0,
    tol: float = 1e-3,
) -> float:
    """Launch angle (degrees) that maximizes horizontal range.

    Range as a function of angle is unimodal (one hump), so a golden-section
    search converges on the peak without needing derivatives.
    """
    def reach(angle_deg: float) -> float:
        return landing_range(speed, angle_deg, params,
                             with_drag=with_drag, launch_height=launch_height)

    lo, hi = 1.0, 89.0
    c = hi - _INV_PHI * (hi - lo)
    d = lo + _INV_PHI * (hi - lo)
    fc, fd = reach(c), reach(d)
    while hi - lo > tol:
        if fc > fd:
            hi, d, fd = d, c, fc
            c = hi - _INV_PHI * (hi - lo)
            fc = reach(c)
        else:
            lo, c, fc = c, d, fd
            d = lo + _INV_PHI * (hi - lo)
            fd = reach(d)
    return 0.5 * (lo + hi)


def solve_launch_angle(
    target_x: float,
    speed: float,
    params: ProjectileParams | None = None,
    *,
    with_drag: bool = True,
    launch_height: float = 0.0,
    tol: float = 1e-3,
    max_iter: int = 60,
) -> float:
    """Find the low-arc launch angle (degrees) that lands at `target_x`.

    Raises:
        ValueError: if the target is out of range for the given launch speed.
    """
    def reach(angle_deg: float) -> float:
        return landing_range(speed, angle_deg, params,
                             with_drag=with_drag, launch_height=launch_height)

    # Bracket the low arc by the true maximum-range angle, not a hard-coded 45
    # deg. Past that angle range falls off, so it's the right upper bound and the
    # largest distance we can possibly reach.
    hi = max_range_angle(speed, params, with_drag=with_drag,
                         launch_height=launch_height)
    max_reach = reach(hi)
    if max_reach < target_x:
        raise ValueError(
            f"target at {target_x:.2f} m is unreachable at {speed:.1f} m/s "
            f"(max range {max_reach:.2f} m at {hi:.1f} deg)"
        )

    lo = 0.0
    for _ in range(max_iter):
        mid = 0.5 * (lo + hi)
        if reach(mid) < target_x:
            lo = mid
        else:
            hi = mid
        if hi - lo < tol:
            break
    return 0.5 * (lo + hi)
