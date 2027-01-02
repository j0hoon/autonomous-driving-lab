<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ST Graph Speed Planning

> **Summary**: Draw blocked regions on a time-vs.-distance graph, choose whether to go first or wait via search, and refine the profile with QP.
>
> **Name Origin**: ST = Station-Time, distance $s$ measured along the path and time $t$
>
> **Abbreviations**: QP (Quadratic Programming) · RMS (Root Mean Square) · IDM (Intelligent Driver Model) · MOBIL (Minimizing Overall Braking Induced by Lane changes) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Optimization-Based Path Planning](../05_path_optimization/README.en.md) · **Run**: From the repository root, run `pip install -e .` then `python 03_planning/07_speed_planning/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/speed_planning/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/07_speed_planning/README.md)

![Two choices on the ST graph](../../assets/figures/st_graph.svg)

## 1. Intuition

Previous planners only looked at stationary obstacles. If a pedestrian crosses the road 3 seconds later, there is no reason to reshape the path. What we must decide is **when to pass**.

Put time on the horizontal axis and distance along the path on the vertical axis. A pedestrian becomes a rectangle saying "30–40 m is blocked during 3–5 s." A slow-moving vehicle becomes a tilted band. Our plan is a single curve on this graph, and its slope is speed. The problem of avoiding moving obstacles turns into **the problem of avoiding stationary shapes**.

Passing below a shape means waiting; passing above it means going first. There is no middle ground.

![Animated example](results/animation.gif)

Driving at a constant speed runs straight into the pedestrian. The speed planner slows down ahead of time and then follows behind the merging vehicle.

## 2. Problem Formulation

- **Inputs**: initial speed, desired speed, list of blocked regions (predictions of other vehicles and pedestrians)
- **Outputs**: acceleration profile over 8 seconds
- **Assumptions**: the path is already fixed; other road users' motion is known accurately, and they do not react to the ego vehicle

| Symbol | Meaning | Value |
| --- | --- | --- |
| $s, v, a$ | Distance to front bumper, speed, acceleration | $0 \le v \le 18$ m/s, $-4 \le a \le 2$ m/s² |
| $v_r$ | Desired speed | 12 m/s |
| $h$ | QP time step | 0.25 s |
| $T$ | Search time step | 1 s |
| $w_v, w_a, w_j$ | Weights for speed, acceleration, jerk | 1, 2, 2 |

The ego vehicle's length is added to the blocked regions in advance, allowing the ego vehicle to be treated as a single point.

## 3. Derivation

**Step 1. Define a good plan.** Track the desired speed while minimizing acceleration, braking, and their rate of change.

$$
J = \sum_k h\left( w_v (v_k - v_r)^2 + w_a a_k^2 + w_j \left(\frac{a_k - a_{k-1}}{h}\right)^2 \right) \qquad (1)
$$

**Step 2. Shapes split the problem in two.** If a blocked region $[s_1, s_2]$ exists from $t_1$ to $t_2$, one of two constraints must hold during that interval:

$$
s(t) \le s_1 \quad (\text{yield}) \qquad \text{or} \qquad s(t) \ge s_2 \quad (\text{go first}) \qquad (2)
$$

Once one branch is chosen, Eq. (1) becomes a QP with inequality constraints only. However, the "or" makes the problem non-convex. With $n$ blocked regions, there are $2^n$ combinations—the same structure as choosing left or right in path optimization.

**Step 3. Choose the passing order via search.** Discretize time into 1-second steps and restrict acceleration to 7 discrete values spaced by 1 m/s². Then the state after one step is

$$
v' = v + aT, \qquad s' = s + vT + \frac{aT^2}{2} \qquad (3)
$$

which lands **exactly** on a grid with spacing 1 m/s in $v$ and 0.5 m in $s$. Because there is no rounding error, dynamic programming finds the optimal solution on this grid:

$$
V_{k+1}(s', v') = \min_a \left[ V_k(s, v) + \text{cost}(v, a) \right], \qquad \infty \text{ if crossing a blocked region} \qquad (4)
$$

**Step 4. Smooth within the chosen order.** Keep only whether the search trajectory goes above or below each shape, and solve the QP with Eq. (2) imposed as linear inequality constraints.

## 4. Analysis and Predictions

**There are distances where neither option is feasible.** Suppose a crosswalk located distance $D$ ahead with width $W$ is blocked from $t_1$ to $t_2$. To yield, the vehicle must stay below $D$ until $t_2$; to go first, it must clear $D + W$ by $t_1$.

$$
D \ge \frac{v^2}{2 \cdot 4} \quad (\text{wait}), \qquad D \le vt_1 + \frac{2t_1^2}{2} - W \quad (\text{go first}) \qquad (5)
$$

When $t_1 = 2$ and $W = 10$, the two bounds meet at $v^2/8 = 2v - 6$, i.e., $v = 12$ m/s. Above this speed, a **dilemma zone** opens up between the two conditions.

**The search runtime scales nearly linearly with the number of blocked regions.** Eq. (4) only needs to check overlap against each region. Solving all combinations explicitly doubles in work with every added region.

> **Predictions**
> 1. Up to 12 m/s, a feasible path exists regardless of where the crosswalk is encountered. Above that speed, a dilemma zone emerges, reaching 7 m in length at 16 m/s.
> 2. Search almost always selects the same passing order as exhaustive enumeration. Because it ignores jerk, it diverges only when two orders have similar costs.
> 3. Exhaustive enumeration is faster when there are few blocked regions, while search wins when there are many.

## 5. Implementation

The `plan` function in [speed_planner.py](speed_planner.py) connects the two stages.

```python
def plan(blocked, v_start, v_wanted, **options):
    found = search(blocked, v_start, v_wanted)                                      # Eq. (4)
    if found is None:
        return None
    smoothed = smooth(*corridor(blocked, found[1]), v_start, v_wanted, **options)   # Eq. (1), (2)
    return smoothed and (smoothed[0], found[1], smoothed[1])
```

Even when the initial speed is not an integer, the grid remains exact because the distance grid shifts as a whole by the initial speed at each step. Since the QP also uses piecewise-constant acceleration every 0.25 s, any plan found by the search automatically satisfies the QP constraints as well.

## 6. Experiments

Full tables are available in [results/tables.md](results/tables.md).

### 6.1 Dilemma Zone

![Dilemma zone](results/dilemma.png)

A crosswalk is blocked from 2 s to 5 s. We varied the distance to the crosswalk and queried the planner to find the feasibility boundaries.

| Speed [m/s] | Pred. Min Wait Dist. [m] | Measured [m] | Pred. Max Pass-First Dist. [m] | Measured [m] | Dilemma Zone [m] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 8 | 8.0 | 8.1 | 10.0 | 10.0 | 0 |
| 12 | 18.0 | 18.1 | 18.0 | 18.0 | 0.1 |
| 14 | 24.5 | 24.6 | 22.0 | 22.0 | 2.6 |
| 16 | 32.0 | 32.0 | 25.0 | 25.0 | **7.0** |
| 18 | 40.5 | 40.6 | 26.0 | 26.0 | **14.6** |

Prediction 1 holds. From 16 m/s onward, accelerating hits the 18 m/s speed limit, so the maximum distance for passing first barely grows. No matter how good the planner is, no solution exists inside this zone. The remedy is not a better planner, but **approaching more slowly or predicting earlier**.

### 6.2 Decisions Flip Abruptly

Driving at 10 m/s while a pedestrian crosses 30 m ahead for 2 seconds.

| Pedestrian Entry Time [s] | Yield Cost | Go-First Cost | Search Choice |
| ---: | ---: | ---: | --- |
| 2.5 | 233 | Infeasible | Yield |
| 3 | 310 | Infeasible | Yield |
| 3.5 | 384 | 12 | Go first |
| 4 | 455 | 8 | Go first |

A 0.5 s difference drops the cost from 310 to 12. Conversely, mispredicting the other agent's arrival time by 0.5 s flips the decision completely. For this reason, speed planning performance depends critically on [prediction](../../06_prediction/01_imm/README.en.md).

### 6.3 Search vs. Exhaustive Enumeration

![Computation time](results/time.png)

We compared the two methods across randomly generated scenarios.

| Blocked Regions | Solvable Scenes | Same Order | Missed by Search | Max Cost Penalty [%] | Search [ms] | Exhaustive [ms] |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 100 | 100 | 0 | 0 | 81 | 20 |
| 4 | 99 | 98 | 0 | 28.7 | 119 | 41 |
| 6 | 59 | 55 | 0 | 96.4 | 145 | 66 |
| 8 | 20 | 19 | 1 | 0 | 188 | 120 |
| 10 | 8 | 8 | 0 | 0 | 190 | 220 |

Search picked the same passing order in 380 out of 386 solvable scenes. However, when it diverged, the cost penalty was larger than anticipated in Prediction 2—up to 96%—because search is blind to jerk and restricts acceleration to 1 m/s² steps. In one scene, it missed a feasible solution altogether.

Prediction 3 also holds, though the crossover point occurs later than expected, around 10 regions. In exhaustive enumeration, most combinations have blocked corridors and are pruned before ever invoking the QP solver. When only a few other agents are present, solving all combinations is both faster and more accurate.

### 6.4 Smoothing

![Smoothing](results/smoothing.png)

| Plan | Max |Accel| [m/s²] | Max Jerk [m/s³] | Jerk RMS [m/s³] | Distance in 8 s [m] |
| --- | ---: | ---: | ---: | ---: |
| Raw search result | 4.00 | 16.0 | 4.00 | 60.5 |
| QP-smoothed result | 2.81 | 5.3 | 1.50 | 57.0 |

Search switches acceleration abruptly every second. QP trades 3.5 m of progress to cut jerk to roughly one-third. Search handles the discrete order; QP handles ride comfort.

## 7. Limitations

- **Assumes exact predictions**: The margin to blocked regions is 0 m. In practice, shapes are inflated according to prediction uncertainty, and a [safety filter](../../02_control/07_safety_filter/README.en.md) is placed downstream. The combined pipeline is shown in [Full-Stack Driving](../../07_integration/01_full_stack/README.en.md).
- **Ignores interactive agents**: If the ego vehicle moves in first, the other agent may yield. Such interactive behavior is covered in [IDM and MOBIL](../../06_prediction/02_idm_mobil/README.en.md).
- **Cannot change the path**: Even when a small lateral nudge would easily bypass an obstacle, the planner only waits.

## 8. Check Your Understanding

1. What does a curve passing "above" (going before) a vehicle driving ahead at 6 m/s in the same direction mean in reality?

<details><summary>Answer</summary>

If it is in the same lane, that would mean passing straight through the leading vehicle, which is physically impossible. A vehicle that is already ahead in the ego lane must only allow yielding. In this chapter, the slow vehicle cuts in from an adjacent lane at 5 s, so passing ahead of it before it merges is meaningful.

</details>

2. If the search time step is halved to 0.5 s while keeping the acceleration step at 1 m/s², what is the resulting distance grid spacing?

<details><summary>Answer</summary>

From Eq. (3), speed has spacing 0.5 m/s and distance has spacing $0.5 \times 0.25 = 0.125$ m. The number of states increases by $2\times$ in speed, $4\times$ in distance, and $2\times$ in time steps— $16\times$ larger overall.

</details>

## References

**Papers**

1. K. Kant, S. W. Zucker, [Toward Efficient Trajectory Planning: The Path-Velocity Decomposition](https://doi.org/10.1177/027836498600500304), International Journal of Robotics Research, 1986<br>Original paper decomposing trajectory planning into path and velocity and solving velocity in the time–distance plane.
2. H. Fan et al., [Baidu Apollo EM Motion Planner](https://arxiv.org/abs/1807.08048), arXiv, 2018<br>Real-world deployment of the dynamic programming + QP speed planning architecture used in this chapter.
3. B. Paden et al., [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([Preprint](https://arxiv.org/abs/1604.07446))<br>Survey illustrating the role of speed planning within the overall planning stack.
