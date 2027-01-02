<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Comprehensive Planner Comparison

> **One-line summary**: Compare five planners by actually driving their paths with the same vehicle and the same controllers.
>
> **Abbreviations**: RRT (Rapidly-exploring Random Tree) · QP (Quadratic Programming) · LQR (Linear Quadratic Regulator) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [A\*](../01_astar/README.en.md), [Hybrid A\*](../02_hybrid_astar/README.en.md), [RRT\*](../03_rrt_star/README.en.md), [Frenet Lattice](../04_frenet_lattice/README.en.md), [Optimization-based Path](../05_path_optimization/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 03_planning/06_comparison/run.py`
>
> **Try it**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/planning_comparison/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/06_comparison/README.md)

## 1. What We Compare

| Planner | Search Method | Vehicle Turning Limits | Optimality | Best-suited Environment |
| --- | --- | --- | --- | --- |
| A\* | Grid | Ignored | Optimal on the grid | Open space, coarse path |
| RRT\* | Random sampling | Ignored | Asymptotically optimal as samples approach infinity | High-dimensional space |
| Hybrid A\* | Motion-primitive grid | Respected | No guarantee | Parking lots, low speed |
| Frenet Lattice | Predefined candidates | Filtered by checking | Optimal among candidates | Roads |
| QP | Continuous optimization | Bounded via second derivative | Optimal within the corridor | Roads |

![Animated example](results/animation.gif)

Dashed lines show the planned paths, and solid lines show the paths actually driven with Pure Pursuit. The vehicle deviates significantly on A\*'s sharp corners.

## 2. Fair Comparison Method

Comparing only the planned path length favors paths that the vehicle cannot actually follow. Therefore, every path is evaluated by **closed-loop tracking performance**.

- Rather than forcing planners designed for different environments into a single ranking, we separate the comparison into open space and road scenarios.
- We use two controllers, [Pure Pursuit](../../02_control/02_pure_pursuit/README.en.md) and [LQR](../../02_control/04_lqr/README.en.md), to avoid favoring paths suited to only one controller.
- All planners are tested on a common vehicle model with steering delay and steering limits, starting aligned with the initial heading of the path.

The full tables are available in [results/tables.md](results/tables.md).

## 3. Open Space

![Open space](results/open_space.png)

Two walls, 3 m/s. A\* and RRT\* planned with obstacles inflated by 2 m.

| Planner | Planning Time [ms] | Length [m] | Pure Pursuit Max Lateral Error [m] | LQR Max Lateral Error [m] | Min Clearance (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| A\* | 48 | 87.9 | 1.924 | 5.397 | **-0.10 / -1.86 (Collision)** |
| RRT\* | 550 | 84.5 | 0.432 | 2.909 | 1.02 / 1.54 |
| Hybrid A\* | 916 | 85.4 | **0.278** | **2.031** | 0.59 / 0.60 |

- **The fastest planner, A\*, collided under both controllers.** This is caused by its $90^\circ$ corners.
- RRT\*'s path also has corners, but at gentler angles, so Pure Pursuit cuts the corners smoothly and passes safely. This result is from a single random seed and varies with the sampled points.
- LQR's tracking error is much larger than Pure Pursuit's. Because LQR only looks at the **curvature at the current position**, it reacts late to sharp bends and then hits the $35^\circ$ steering limit without being able to recover. Pure Pursuit looks ahead and starts steering in advance.

Hybrid A\* only allowed forward motion here because the controllers in this experiment only support forward driving.

## 4. Road

![Road](results/road.png)

Three obstacles, 10 m/s.

| Planner | Planning Time [ms] | Max Curvature [1/m] | Pure Pursuit Max Lateral Error [m] | LQR Max Lateral Error [m] | Min Clearance (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lattice | 581 (entire drive) | 0.015 | **0.057** | **0.293** | 0.28 / 0.16 |
| QP | 124 (8 QPs) | 0.040 | 0.120 | 0.539 | **0.54 / 0.37** |

Both planners completed the drive safely under both controllers, though with different characteristics.

- **Lattice** produces gentler curvature, but passes close to obstacles. It planned for a 0.3 m margin, which shrank to 0.16 m under LQR due to tracking error.
- **QP** tries to return quickly to the reference path, resulting in higher curvature, but maintains larger clearance because it constructs a rectangular corridor that leaves room even around the rounded corners of obstacles.

Planning times are not directly comparable: Lattice's figure is the sum of replanning every 0.2 s (about 6 ms per cycle), whereas QP planned the entire road once.

## 5. Conclusions

1. **The planning margin must exceed the tracking error.** A\* failed to satisfy this and collided, while Lattice lost nearly half of its margin to tracking error.
2. **Planners and controllers cannot be chosen independently.** Even on the exact same path, maximum lateral error differed by 3–7x depending on the controller.
3. **The vehicle model must enter somewhere in the pipeline.** Put it into the search (Hybrid A\*), filter candidates with it (Lattice), or enforce it as constraints (QP). If you omit it, the controller pays the price.

| Situation | Recommendation |
| --- | --- |
| Unstructured low-speed space such as a parking lot | Hybrid A\* followed by QP smoothing |
| Laned road, fast reaction | Frenet Lattice |
| Laned road, narrow corridor | Select a corridor first, then QP |
| High-dimensional space or maps hard to discretize into a grid | RRT\* |

## 6. Experiments

- Obstacles are static. Moving obstacles require prediction and planning along the time axis.
- There is only one scenario per environment, so small numerical differences cannot be used to establish a ranking.
- The controllers were not re-tuned for this experiment. Tuning could reduce LQR's error, though the steering limit would still remain.
- Exact vehicle localization is assumed.
- Computation times were measured in Python on a single PC and should only be used as a relative reference.

## References

**Papers**

1. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([Open-access version](https://arxiv.org/abs/1604.07446))<br>A theoretical survey comparing planner completeness, optimality, and computational complexity.
2. D. González, J. Pérez, V. Milanés, F. Nashashibi, [A Review of Motion Planning Techniques for Automated Vehicles](https://doi.org/10.1109/TITS.2015.2498841), IEEE Transactions on Intelligent Transportation Systems, 2016<br>Taxonomy dividing planners into graph search, sampling, interpolation, and optimization.
3. M. Althoff, M. Koschi, S. Manzinger, [CommonRoad: Composable Benchmarks for Motion Planning on Roads](https://doi.org/10.1109/IVS.2017.7995802), IEEE Intelligent Vehicles Symposium, 2017<br>A methodology for fair benchmarking by fixing vehicle models, cost functions, and scenarios.
