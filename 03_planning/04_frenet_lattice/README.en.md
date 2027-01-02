<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Frenet Lattice Planner

> **One-line summary**: Generate many smooth trajectory candidates relative to the road, and pick the lowest-cost one among those that are safe.
>
> **Name breakdown**: Frenet = named after the mathematician Jean Frédéric Frenet, who formulated the coordinate system moving along a curve · Lattice = grid, referring to the regularly spaced set of trajectory candidates
>
> **Abbreviations**: CARLA (Car Learning to Act, a driving simulator)
>
> **Read first**: [Frenet Coordinates](../../00_foundations/01_frenet/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 03_planning/04_frenet_lattice/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/frenet_lattice/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/04_frenet_lattice/README.md)

![Frenet lattice](../../assets/figures/frenet_lattice.svg)

## 1. Intuition

On a road, there is no need to search the entire map. Most of the job is simply "follow the lane, shifting slightly left or right to get around things." In Frenet coordinates stretched along the road, this reduces to choosing what lateral offset $d$ to move to.

So we pick a few target offsets $d$ and durations, connect the current state to each with a smooth curve, discard any that collide or exceed physical limits, and select the best one. This process repeats every 0.2 seconds.

The key question is: **Does generating more candidates make driving better?**

![Animated example](results/animation.gif)

Every 0.2 seconds, 81 candidates are regenerated. Red shows discarded candidates, green shows feasible candidates, and orange shows the selected trajectory.

## 2. Problem Definition

- **Input**: Reference path, current state $(s, \dot{s}, \ddot{s}, d, \dot{d}, \ddot{d})$, obstacles
- **Output**: Time-parameterized trajectory $s(t), d(t)$
- **Assumptions**: Obstacles are static, and the vehicle tracks the planned trajectory exactly

| Symbol | Meaning |
| --- | --- |
| $T$ | Trajectory duration (time) |
| $d_f$ | Terminal lateral offset |
| $v_f$ | Terminal speed |
| $D$ | Lane-change width |
| $\tau$ | Normalized time $t/T$ |
| $\kappa$ | Road curvature |

## 3. Derivation

**Step 1. The lateral trajectory is a quintic polynomial.** Let us minimize the integral of squared jerk, which degrades ride comfort.

$$
\min \int_0^T \dddot{d}(t)^2 dt \qquad (1)
$$

By the calculus of variations, the sixth derivative of the optimal solution must be zero. Thus it is a quintic polynomial, whose 6 coefficients are uniquely determined by the position, velocity, and acceleration at both endpoints.

**Step 2. Solve for the coefficients.** Subtracting the contribution of the initial state leaves differences $h$, $\Delta v$, and $\Delta a$, giving the coefficients of $t^3, t^4, t^5$ as

$$
h = d_f - d_0 - \dot{d}_0 T - \frac{1}{2}\ddot{d}_0 T^2, \qquad \Delta v = \dot{d}_f - \dot{d}_0 - \ddot{d}_0 T, \qquad \Delta a = \ddot{d}_f - \ddot{d}_0 \qquad (2)
$$

$$
c_3 = \frac{20h - 8\Delta v T + \Delta a T^2}{2T^3}, \qquad c_4 = \frac{-15h + 7\Delta v T - \Delta a T^2}{T^4}, \qquad c_5 = \frac{12h - 6\Delta v T + \Delta a T^2}{2T^5} \qquad (3)
$$

**Step 3. The longitudinal trajectory is a quartic polynomial.** If we only match the terminal speed without specifying how far along the road to travel, one boundary condition is removed, reducing the degree to a quartic.

**Step 4. Select by cost.**

$$
J = w_j \int_0^T (\dddot{d}^2 + \dddot{s}^2) dt + w_t T + w_d d_f^2 + w_v (v_f - v_{ref})^2 \qquad (4)
$$

**Step 5. Discard infeasible candidates.** Each candidate is transformed back into Cartesian coordinates to check curvature, lateral acceleration, and clearance to obstacles.

## 4. Analysis and Predictions

A lane change of width $D$ starting and ending at rest laterally is $d(t) = D(10\tau^3 - 15\tau^4 + 6\tau^5)$. Differentiating twice to find the peak and differentiating three times to integrate gives

$$
\max|\ddot{d}| = \frac{10}{\sqrt{3}}\frac{D}{T^2} \approx 5.77\frac{D}{T^2}, \qquad \int_0^T \dddot{d}^2 dt = \frac{720D^2}{T^5} \qquad (5)
$$

On a curved road, the centripetal acceleration $v^2\kappa$ needed to follow the road is added on top.

$$
a_{max} \approx v^2\kappa + \frac{10}{\sqrt{3}}\frac{D}{T^2} \qquad (6)
$$

> **Predictions**
> 1. Doubling the lane-change duration reduces lateral acceleration to 1/4 and jerk cost to 1/32.
> 2. On a curve, the same lane change is harder by $v^2\kappa$.
> 3. Increasing the number of candidates increases computation time proportionally and makes driving progressively smoother.

## 5. Implementation

[lattice.py](lattice.py) packs all candidates into a single array and evaluates them in a vectorized batch.

```python
s = quartic(s_state, self.speed, self.duration)
d = quintic(d_state, (self.offset, 0.0, 0.0), self.duration)                          # Eq. (2), (3)
x, y, yaw, curvature, speed = to_cartesian(self.road, t, evaluate(s, t), evaluate(d, t))
feasible = np.abs(curvature).max(axis=1) < MAX_CURVATURE
feasible &= np.abs(speed**2 * curvature).max(axis=1) < MAX_LATERAL_ACCEL
feasible &= self.road.car_clearance(x, y, yaw).min(axis=1) > self.margin
```

`drive` replans every 0.2 seconds. If no new feasible solution is found, **it continues following the previous trajectory.** Section 6.2 shows why this single line is essential.

## 6. Experiments

**Setup**: v = 10 m/s. The avoidance experiment places 3 obstacles on an S-shaped road, combining 3 terminal durations (3, 4, 5 s) with 3 target speeds. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Lane-Change Duration

![Lane change](results/lane_change.png)

Width is 3.5 m, and the curve is a left turn with a 50 m radius. Values are peak lateral acceleration [m/s²].

| $T$ [s] | Straight: Predicted | Straight: Measured | Curve: Predicted | Curve: Measured | Jerk² Integral: Predicted | Measured |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 5.05 | 4.96 | 7.05 | 7.00 | 275.62 | 275.64 |
| 3 | 2.25 | 2.21 | 4.25 | 4.23 | 36.30 | 36.30 |
| 4 | 1.26 | 1.25 | 3.26 | 3.25 | 8.61 | 8.61 |
| 6 | 0.56 | 0.56 | 2.56 | 2.55 | 1.13 | 1.13 |

Predictions 1 and 2 hold within 2%. If the comfort limit is set to 2.5 m/s², 3 s suffices on a straight road, whereas even 6 s is not enough on this curve.

### 6.2 Are More Candidates Better?

![Avoidance](results/avoidance.png)

In the figure above, green shows feasible candidates and pink shows discarded candidates.

| Lateral Candidates | Total Candidates | Planning Time [ms] | Without Fallback to Previous Trajectory | Jerk² Integral | Minimum Clearance [m] |
| ---: | ---: | ---: | --- | ---: | ---: |
| 3 | 27 | 1.0 | Finished | 20.2 | 0.33 |
| 5 | 45 | 1.4 | Finished | 16.4 | 0.30 |
| 9 | 81 | 2.1 | **Failed** | 28.7 | 0.29 |
| 17 | 153 | 3.5 | **Failed** | 11.9 | 0.29 |
| 33 | 297 | 6.3 | **Failed** | 13.0 | 0.29 |
| 65 | 585 | 12.4 | Finished | 23.7 | 0.28 |

**Prediction 3 is only half right.** Computation time scaled almost linearly with the number of candidates, but driving did not consistently get smoother. More surprisingly, increasing the candidate count introduced **failures where the planner stopped claiming no solution existed.**

Inspecting the moment of failure revealed that the previous trajectory had a clearance of 0.292 m—8 mm shy of the 0.3 m threshold.

1. When candidates are densely packed, the lowest-cost trajectory skims right along the constraint boundary.
2. Collisions are only checked at discrete samples roughly 0.1 s apart. When replanning 0.2 s later, the sampling points shift, so a trajectory that just passed can now register as violating the threshold.
3. Because the vehicle is already beside the obstacle with no time left to swerve wider, every candidate is rejected.

Allowing fallback to the previous trajectory enabled completion in all cases. The reason smoothness does not improve monotonically is similar: Eq. (4) measures the cost of a **single** plan, not the overall trajectory formed by switching between consecutive plans.

**Takeaway**: The quality of a lattice planner depends less on the number of candidates than on keeping consecutive replans consistent with one another.

## 7. Limitations

- **Only produces predefined shapes**: Because each maneuver shifts monotonically in one direction at a time, it cannot generate an S-shaped swerve within a single trajectory. [Optimization-Based Trajectory Planning](../05_path_optimization/README.en.md) does not have this restriction.
- **Unsuitable at low speeds**: Parameterizing $d$ as a function of time can produce trajectories where a nearly stationary car moves sideways. At low speeds, $d(s)$ is used instead.
- **Needs generous margins**: Treating clearance purely as a hard constraint pushes trajectories right up against the limit. It is common practice to also include obstacle distance in the cost function.

## 8. Check Questions

1. In a 3.5 m-wide lane change on a straight road, what is the minimum duration required to keep lateral acceleration below 1 m/s²?

<details><summary>Answer</summary>

From Eq. (5), $T \ge \sqrt{5.77 \times 3.5 / 1} \approx 4.5$ seconds.

</details>

2. What happens if only position is used as the initial state when replanning, setting lateral velocity and acceleration to 0?

<details><summary>Answer</summary>

Lateral velocity and acceleration become discontinuous every time the plan updates. A vehicle that was already moving laterally effectively restarts from rest on each cycle, slowing down the lane change and causing steering jitter.

</details>

## References

**Papers**

1. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>The original paper introducing cost-based selection over longitudinal and lateral polynomial candidates.
2. M. Werling, S. Kammel, J. Ziegler, L. Gröll, [Optimal Trajectories for Time-Critical Street Scenarios Using Discretized Terminal Manifolds](https://doi.org/10.1177/0278364911423042), International Journal of Robotics Research, 2012<br>Analyzes how discretizing the terminal state space affects the resulting trajectories.
3. M. McNaughton, C. Urmson, J. M. Dolan, J.-W. Lee, [Motion Planning for Autonomous Driving with a Conformal Spatiotemporal Lattice](https://doi.org/10.1109/ICRA.2011.5980223), ICRA, 2011 ([Free public version](https://www.ri.cmu.edu/publications/motion-planning-for-autonomous-driving-with-a-conformal-spatiotemporal-lattice/))<br>A different family of lattice planner that searches a spatiotemporal grid conformed to the road geometry.

**Further Reading**

- Frenet Optimal Trajectory example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
