"""Entry point for the projectile simulator.

Usage:
    python main.py                       # default baseball, 35 m/s, 45 deg
    python main.py --speed 40 --angle 30 # change the shot
    python main.py --target 50           # solve the angle to hit x = 50 m
    python main.py --sweep               # range-vs-angle, find the best angle
"""

from __future__ import annotations

import argparse

import matplotlib.pyplot as plt
import numpy as np

from projectilesim import (
    ProjectileParams,
    flight_stats,
    max_range_angle,
    simulate,
    solve_launch_angle,
)


def print_stats(speed: float, angle: float, p: ProjectileParams) -> None:
    """Print a side-by-side flight summary with and without drag."""
    print(f"launch: {speed:.1f} m/s @ {angle:.1f} deg")
    for label, drag in (("no drag ", False), ("with drag", True)):
        s = flight_stats(speed, angle, p, with_drag=drag)
        print(f"  [{label}] range {s.range_m:6.2f} m | apex {s.apex_m:5.2f} m | "
              f"flight {s.time_of_flight_s:4.2f} s | impact {s.impact_speed_ms:5.2f} m/s")


def plot_trajectories(args, p: ProjectileParams) -> None:
    """The default view: drag vs. ideal arc, optionally aimed at a target."""
    fig, ax = plt.subplots(figsize=(9, 5))

    ideal = simulate(args.speed, args.angle, p, with_drag=False)
    drag = simulate(args.speed, args.angle, p, with_drag=True)
    ax.plot(ideal[:, 0], ideal[:, 1], "tab:blue", lw=2,
            label=f"No drag  (range {ideal[-1, 0]:.1f} m)")
    ax.plot(drag[:, 0], drag[:, 1], "tab:red", lw=2,
            label=f"With drag (range {drag[-1, 0]:.1f} m)")

    print_stats(args.speed, args.angle, p)

    if args.target is not None:
        angle = solve_launch_angle(args.target, args.speed, p, with_drag=True)
        shot = simulate(args.speed, angle, p, with_drag=True)
        ax.plot(shot[:, 0], shot[:, 1], "tab:green", lw=2, ls="--",
                label=f"Aimed @ {angle:.1f} deg to hit {args.target:.0f} m")
        ax.scatter([args.target], [0], c="black", zorder=5, marker="x", s=80,
                   label="Target")
        print(f"  solved angle to hit {args.target:.1f} m (with drag): {angle:.2f} deg")

    ax.axhline(0, color="gray", lw=0.8)
    ax.set_title("Projectile trajectory: air drag vs. ideal parabola")
    ax.set_xlabel("horizontal distance (m)")
    ax.set_ylabel("height (m)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax.set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f"saved {args.out}")


def plot_sweep(args, p: ProjectileParams) -> None:
    """Range as a function of launch angle, with the optimum marked.

    The headline result: without drag the best angle is exactly 45 deg, but drag
    shifts the optimum to a lower angle (a flatter shot spends less time fighting
    drag on the way up). This plot makes that shift visible.
    """
    fig, ax = plt.subplots(figsize=(9, 5))
    angles = np.linspace(1, 89, 89)

    for label, drag, color in (("No drag", False, "tab:blue"),
                               ("With drag", True, "tab:red")):
        ranges = [flight_stats(args.speed, a, p, with_drag=drag).range_m for a in angles]
        best = max_range_angle(args.speed, p, with_drag=drag)
        best_range = flight_stats(args.speed, best, p, with_drag=drag).range_m
        ax.plot(angles, ranges, color, lw=2, label=f"{label}")
        ax.scatter([best], [best_range], color=color, zorder=5)
        ax.annotate(f"{best:.1f} deg", (best, best_range),
                    textcoords="offset points", xytext=(6, 6), color=color)
        print(f"  best angle [{label:9}] : {best:5.2f} deg  ->  range {best_range:.2f} m")

    ax.set_title(f"Range vs. launch angle at {args.speed:.0f} m/s\n"
                 "drag shifts the optimum below the textbook 45 deg")
    ax.set_xlabel("launch angle (deg)")
    ax.set_ylabel("range (m)")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    out = args.out.replace(".png", "_sweep.png") if args.out.endswith(".png") else args.out
    fig.savefig(out, dpi=130)
    print(f"saved {out}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=35.0, help="launch speed (m/s)")
    parser.add_argument("--angle", type=float, default=45.0, help="launch angle (deg)")
    parser.add_argument("--target", type=float, default=None,
                        help="if set, solve the angle to land at this x (m)")
    parser.add_argument("--sweep", action="store_true",
                        help="plot range vs. angle and find the optimal angle")
    parser.add_argument("--out", default="assets/demo.png", help="output plot path")
    args = parser.parse_args()

    p = ProjectileParams()
    try:
        if args.sweep:
            plot_sweep(args, p)
        else:
            plot_trajectories(args, p)
    except ValueError as err:
        raise SystemExit(f"error: {err}")


if __name__ == "__main__":
    main()
