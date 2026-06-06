"""Tests for the projectile model and solvers.

Run with:  python -m pytest    (or just: python tests/test_projectile.py)

Each test pins a property the physics must satisfy, so a future change that
breaks the model fails loudly instead of silently producing wrong numbers.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from projectilesim import (  # noqa: E402
    ProjectileParams,
    flight_stats,
    landing_range,
    max_range_angle,
    simulate,
    solve_launch_angle,
)

GRAVITY = 9.81


def test_no_drag_matches_analytic_range():
    """Without drag the simulator must match the textbook range formula."""
    speed, angle = 30.0, 40.0
    analytic = speed ** 2 * math.sin(2 * math.radians(angle)) / GRAVITY
    numeric = landing_range(speed, angle, with_drag=False)
    assert abs(numeric - analytic) < 0.05  # within 5 cm of the exact answer


def test_drag_reduces_range():
    """Air resistance can only shorten the flight, never lengthen it."""
    speed, angle = 35.0, 45.0
    assert landing_range(speed, angle, with_drag=True) < \
        landing_range(speed, angle, with_drag=False)


def test_no_drag_optimum_is_45_degrees():
    """The classic result: max range without drag is at exactly 45 degrees."""
    assert abs(max_range_angle(35.0, with_drag=False) - 45.0) < 0.1


def test_drag_optimum_below_45():
    """With drag the optimal angle drops below 45 degrees."""
    assert max_range_angle(35.0, with_drag=True) < 45.0


def test_solver_hits_its_target():
    """The angle the solver returns must actually land on the target."""
    speed, target = 35.0, 50.0
    angle = solve_launch_angle(target, speed, with_drag=True)
    landed = landing_range(speed, angle, with_drag=True)
    assert abs(landed - target) < 0.5  # within half a meter


def test_unreachable_target_raises():
    """Asking for a distance beyond max range is an error, not a wrong answer."""
    try:
        solve_launch_angle(10_000.0, 35.0, with_drag=True)
    except ValueError:
        return
    raise AssertionError("expected ValueError for an unreachable target")


def test_symmetric_launch_lands_at_same_speed_without_drag():
    """Energy conservation: with no drag, impact speed equals launch speed."""
    stats = flight_stats(40.0, 35.0, with_drag=False)
    assert abs(stats.impact_speed_ms - 40.0) < 0.05


def test_trajectory_starts_at_origin():
    """A ground launch begins at (0, 0)."""
    traj = simulate(20.0, 30.0, with_drag=True)
    assert abs(traj[0, 0]) < 1e-9 and abs(traj[0, 1]) < 1e-9


if __name__ == "__main__":
    # Tiny runner so the file works without pytest installed.
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"ok  {fn.__name__}")
    print(f"\n{len(fns)} passed")
