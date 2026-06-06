# Projectile Trajectory Simulator

![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-013243?style=for-the-badge&logo=numpy&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-11557C?style=for-the-badge&logo=plotly&logoColor=white)
![Tests](https://img.shields.io/badge/tests-8%20passing-brightgreen?style=for-the-badge)

A physics simulator for projectile motion **with air resistance**. It compares
the real (drag) trajectory against the textbook parabola, finds the launch angle
that hits a target, and finds the angle of maximum range, showing how much the
"ignore air resistance" assumption actually costs.

![demo](assets/demo.png)

> Same launch (35 m/s, 45°): the ideal parabola (**blue**) predicts a 125 m
> range, but quadratic air drag (**red**) cuts it to 84 m, a 33% overestimate.
> The **green** dashed arc is the simulator solving the inverse problem: what
> angle lands a shot exactly on the target at 50 m (answer: 14.5°).

## Tech stack

- **Python 3** core
- **NumPy** for the state vector and the RK4 integrator
- **Matplotlib** for the trajectory and range plots

## Features

- 2D projectile model with quadratic drag `F = ½·ρ·Cd·A·v²`
- Fixed-step **RK4** numerical integration (the drag equations have no closed
  form, so they have to be integrated)
- Drag-vs-ideal trajectory comparison with exact ground-impact interpolation
- **Inverse solver:** bisection search for the launch angle that hits a target
- **Range-vs-angle sweep** that finds the optimal launch angle and shows how drag
  shifts it below the textbook 45°
- Flight stats: range, apex height, time of flight, impact speed
- Configurable projectile (mass, diameter, drag coefficient, air density)
- Unit tests checking the physics against known analytic results

## Results it demonstrates

Running `python main.py --sweep` produces this, the headline physics result:

![sweep](assets/demo_sweep.png)

> Without drag, maximum range is at exactly **45°** (the textbook answer). With
> drag it shifts down to about **42°**: a flatter shot spends less time climbing
> and fighting drag on the way up. The simulator finds both numerically.

## How it works

**The model.** A projectile moving fast through air feels a drag force
proportional to the *square* of its speed, always opposing its motion. Adding
that to gravity makes the equations of motion nonlinear, so there's no formula
for the path. The simulator integrates them step by step with a 4th-order
Runge–Kutta (RK4) integrator, accurate enough to compare cleanly against the
drag-free analytic parabola (the tests check it matches to within 5 cm).

**Aiming at a target** is an inverse problem with no closed form once drag is
present. Range increases monotonically with launch angle from 0 up to the
max-range angle, so the solver brackets the search there and uses **bisection** to
converge on the angle that lands on the target.

**Finding the best angle** uses a **golden-section search**, since range as a
function of angle is unimodal (one hump). This is what locates the drag-shifted
optimum without needing any calculus.

## What I learned

- How much the "ignore air resistance" assumption distorts real range (here a 33%
  overestimate), and why drag bites harder on light, large objects.
- Why nonlinear dynamics force numerical integration, and why RK4 earns its extra
  arithmetic over plain Euler in accuracy per step.
- That "aim at a target" and "find the best angle" are inverse/optimization
  problems with no formulas once drag is in play, and how simple numerical methods
  (bisection, golden-section) solve them robustly.

## How to run

```bash
pip install -r requirements.txt

python main.py                       # baseball, 35 m/s @ 45 deg, drag vs ideal
python main.py --speed 40 --angle 30 # change the shot
python main.py --target 50           # solve the angle to land at x = 50 m
python main.py --sweep               # range vs angle, find the optimal angle

python -m pytest                     # or: python tests/test_projectile.py
```

## How it could be improved

- Add the **Magnus effect** (spin-induced lift) for curveballs / backspin.
- Let air density fall off with altitude for long-range shots.
- Add a 3D version with crosswind.
