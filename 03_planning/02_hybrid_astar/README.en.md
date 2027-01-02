<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Hybrid A\*

> **One-line summary**: Incorporate vehicle motion into A\* search so that it finds only drivable paths from the start.
>
> **Etymology**: Hybrid A\* = combining grid search (A\*) with continuous vehicle motion
>
> **Abbreviations**: RMS (Root Mean Square) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [A\*](../01_astar/README.en.md), [Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md) · **Run**: After `pip install -e .` at the repository root, `python 03_planning/02_hybrid_astar/run.py` (~20 s)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/hybrid_astar/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/02_hybrid_astar/README.md)

![A\* and Hybrid A\*](../../assets/figures/hybrid_astar.svg)

## 1. Intuition

An A\* path connects cell centers. Because a car cannot turn in place, it cannot follow a path with $90^\circ$ corners.

Instead of stepping cell by cell, Hybrid A\* advances using **vehicle motion**. It rolls slightly forward or backward with the steering wheel set to left, center, or right, and stores the resulting continuous pose directly. The grid is used only to decide whether a similar pose has already been visited.

However, adding heading angle to the state greatly increases the search space. The key question is: **can we keep the search tractable while respecting the vehicle's kinematic constraints?**

![Animated example](results/animation.gif)

Both heuristics explore at the same speed. Knowing the walls, the right one explores only one-fifth as many nodes, finds a path, and departs first.

## 2. Problem Definition

- **Input**: Obstacle map, start pose $(x, y, \theta)$, goal pose
- **Output**: A collision-free sequence of poses satisfying the minimum turning radius constraint
- **Assumptions**: Obstacles are static, and speeds are low enough that tire slip is negligible

The vehicle footprint is covered by three circles of radius 1.3 m for collision checking.

| Symbol | Meaning |
| --- | --- |
| $R$ | Minimum turning radius used for planning |
| $L$ | Wheelbase (2.7 m) |
| $\delta_{p}$ | Maximum steering angle used for planning ($30^\circ$) |
| $\sigma$ | Signed arc length of a single motion primitive (negative for reverse) |
| $\kappa$ | Curvature: one of $-1/R$, $0$, or $1/R$ |
| $r_c$ | Radius of each circle covering the vehicle (1.3 m) |

## 3. Derivation

**Step 1. Determine the turning radius.** From the bicycle model, $\kappa = \tan\delta / L$, so

$$
R = \frac{L}{\tan\delta_p} = 4.68 \text{ m} \qquad (1)
$$

The vehicle's physical steering limit is $35^\circ$. Planning uses only up to $30^\circ$, leaving $5^\circ$ of margin for the controller to correct tracking errors.

**Step 2. Compute a single motion step analytically.** With constant curvature, the vehicle traces a circular arc. The chord connecting the start and end poses has the average of the two headings.

$$
x' = x + c\cos\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad y' = y + c\sin\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad \theta' = \theta + \kappa\sigma \qquad (2)
$$

$$
c = \sigma\frac{\sin(\kappa\sigma/2)}{\kappa\sigma/2} \qquad (3)
$$

**Step 3. Define the cost.** Penalize reversing and frequent steering changes.

$$
\Delta g = \lvert\sigma\rvert \cdot (1 \text{ or } 2) + 0.3 \cdot [\text{steering or direction changes}] \qquad (4)
$$

The multiplier for reverse motion is 2.

**Step 4. Use an obstacle-aware heuristic.** Ignoring heading and turning radius, precompute a 2D Dijkstra distance table $h_{2D}$ backward from the goal.

$$
h = \max(h_{euclid}, h_{2D}) \qquad (5)
$$

Since grid paths can be up to 8.2% longer than true Euclidean paths (Eq. (5) in [A\*](../01_astar/README.en.md)), the implementation divides the table by 1.082 and subtracts one cell width to avoid overestimation.

**Step 5. Reach the goal exactly.** Stepping by fixed arc lengths alone cannot land on the exact goal pose. Therefore, during expansion, the planner periodically attempts a **Dubins curve** (arc-line-arc) to the goal and terminates immediately if it is collision-free.

## 4. Analysis and Predictions

How much clearance is needed to turn around using forward motion only? Facing a wall head-on at full steering lock, the rear axle traces a circle of radius $R$, while the front axle traces a wider circle. The required distance to the wall is

$$
d_{min} = \sqrt{R^2 + L^2} + r_c = 5.40 + 1.30 = 6.70 \text{ m} \qquad (6)
$$

> **Predictions**
> 1. The obstacle-aware heuristic substantially reduces the number of expanded nodes.
> 2. When the distance to the wall is less than 6.70 m, no forward-only solution exists, whereas allowing reverse yields a solution.
> 3. A Hybrid A\* path produces smaller tracking error than an A\* path.

## 5. Implementation

In [hybrid_astar.py](hybrid_astar.py), neighbor generation is what differs from A\*.

```python
for direction, turn in primitives:
    s = direction * np.array([0.5, 1.0, ARC])
    x, y, yaw = advance(pose, turn / RADIUS, s)                            # Eq. (2), (3)
    arc = np.column_stack([x, y, np.broadcast_to(yaw, s.shape)])
    if world.car_clearance(*arc.T).min() <= 0.0:
        continue
    new = cost + ARC * (1.0 if direction > 0 else REVERSE_COST)            # Eq. (4)
```

The grid used to discretize visited nodes is 1 m × 1 m × $15^\circ$. Because only one pose is kept per cell, **optimality is not guaranteed.** That is the trade-off of being "hybrid."

The Dubins curve solver is in [dubins.py](dubins.py). Across 500 random pose pairs, the endpoint error was verified to be at most $10^{-13}$.

## 6. Experiments

**Setup**: Same map as [A\*](../01_astar/README.en.md), motion primitive length 1.5 m. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Obstacle-Aware Heuristic

![Search](results/search.png)

| Condition | Expanded nodes | Path length [m] | Time [s] |
| --- | ---: | ---: | ---: |
| Straight-line heuristic | 10696 | 90.6 | 9.1 |
| Obstacle-aware heuristic | 2071 | 88.0 | 1.8 |

Prediction 1 holds. Expanded nodes drop to one-fifth. The straight-line heuristic forces the search into dead-end pockets behind walls.

### 6.2 Space to Turn Around

Starting facing the wall head-on, the start position was shifted closer and closer to the wall.

| Distance to wall [m] | 6.0 | 6.2 | 6.4 | 6.6 | 6.8 | 7.0 |
| --- | --- | --- | --- | --- | --- | --- |
| Forward-only solution | None | None | None | None | Found | Found |

The threshold lies between 6.6 m and 6.8 m, matching the 6.70 m from Eq. (6). At a distance of 5 m, enabling reverse finds a path that backs up slightly and then turns out (right panel of the figure above).

### 6.3 Can the Vehicle Actually Follow It?

![Tracking](results/tracking.png)

Both paths were tracked with [Pure Pursuit](../../02_control/02_pure_pursuit/README.en.md) at 3 m/s.

| Path | Lateral error RMS [m] | Max lateral error [m] | Min clearance during driving [m] |
| --- | ---: | ---: | ---: |
| A\* | 0.480 | 1.924 | **-0.10 (collision)** |
| Hybrid A\* | 0.126 | 0.278 | 0.59 |

Prediction 3 holds. Even though A\* inflated obstacles by 2 m during planning, the vehicle still collided because it could not follow the sharp corners and drifted 1.9 m outward. **A collision-free path is not the same as collision-free driving.**

**Takeaway**: Putting the vehicle model into the search increases per-step cost, but a good heuristic wins most of that cost back.

## 7. Limitations

- **Wiggly paths**: With only three steering choices, the path oscillates left and right even on straight sections. In practice, it is smoothed with [path optimization](../05_path_optimization/README.en.md).
- **Discontinuous curvature**: Transitioning from a straight segment to a circular arc requires an instantaneous steering jump, which is acceptable only at low speed.
- **No time dimension**: Moving obstacles cannot be avoided.

## 8. Check Questions

1. What goes wrong if planning uses the entire $35^\circ$ steering limit?

<details><summary>Answer</summary>

On the sharpest turns, the controller has no remaining steering margin to turn tighter. If the vehicle drifts outward, it cannot recover, eliminating the safety margin built into the plan.

</details>

2. What changes if the final connecting curve is switched from Dubins to Reeds-Shepp?

<details><summary>Answer</summary>

Reeds-Shepp curves also allow reverse segments. For goals that require backing in at the end, such as parking, the search can terminate sooner.

</details>

## References

**Papers**

1. D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1177/0278364909359210), International Journal of Robotics Research, 2010 ([Open-access version](https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf))<br>Core paper explaining how the two heuristics are combined (the open-access link is the 2008 precursor paper).
2. J. A. Reeds, L. A. Shepp, [Optimal Paths for a Car that Goes Both Forwards and Backwards](https://doi.org/10.2140/pjm.1990.145.367), Pacific Journal of Mathematics, 1990<br>Original paper on shortest paths when reversing is permitted.
3. L. E. Dubins, [On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents](https://doi.org/10.2307/2372560), American Journal of Mathematics, 1957<br>Original paper proving that forward-only shortest paths consist of circular arcs and straight line segments.

**Further Reading**

- D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, *Practical Search Techniques in Path Planning for Autonomous Driving*, AAAI Workshop, 2008
- Hybrid A\* example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
