<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Coordinate Transformation and the Frenet Frame

> **Summary**: Express the vehicle's position not as map coordinates $(x, y)$, but as "how far along the road it has traveled, and how far off the road it has deviated."
>
> **Name Origin**: Frenet = named after mathematician Jean Frédéric Frenet, who formulated the moving coordinate frame along a curve
>
> **Abbreviations**: LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control)
>
> **Prerequisites**: None · **Run**: From the repository root, run `pip install -e .` then `python 00_foundations/01_frenet/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/frenet/?lang=en)

![Frenet coordinate frame](../../assets/figures/frenet_frame.svg)

## 1. Intuition

Saying "the vehicle is at $(132.4, 58.1)$" does not tell you whether it is driving well. Saying "it has traveled 80 m from the start and is 0.3 m to the left of the lane center" is immediately clear. The second description uses Frenet coordinates.

- $s$: distance traveled along the road
- $d$: lateral offset from the road (positive to the left)

Even a curved road becomes a straight line when viewed in $(s, d)$, making control and planning much easier. Still, there is a question to check: **what is the cost of straightening the road?**

![Animated example](results/animation.gif)

Even when driving side by side at the same speed, the $s$ coordinate of the car on the inside of a curve increases the fastest.

## 2. Problem Formulation

- **Inputs**: vehicle position $\mathbf{p} = (x, y)$, heading angle $\theta$, reference path $\mathbf{r}(s)$
- **Outputs**: $s$, $d$, heading error $\theta_e$
- **Assumptions**: the path is smooth, and the vehicle is closer to the path than to the path's center of curvature ($\kappa d < 1$)

| Symbol | Meaning |
| --- | --- |
| $\mathbf{r}(s)$ | Point on the reference path |
| $\theta_r$ | Heading angle of the path |
| $\mathbf{t}, \mathbf{n}$ | Unit tangent vector and left-pointing unit normal vector of the path |
| $\kappa$ | Path curvature, positive for left turns |
| $\theta_e$ | Heading error, $\theta - \theta_r$ |
| $h$ | Spacing between path waypoints |

The lateral error $e$ in the control chapters is the same quantity as $d$ here.

## 3. Derivation

**Step 1. Place the coordinate axes on the road.** The tangent and normal vectors are determined by the path heading angle.

$$
\mathbf{t} = \begin{bmatrix} \cos\theta_r \\
\sin\theta_r \end{bmatrix}, \qquad
\mathbf{n} = \begin{bmatrix} -\sin\theta_r \\
\cos\theta_r \end{bmatrix} \qquad (1)
$$

**Step 2. Decompose the position.** At the closest path point to the vehicle, the vector from the path point to the vehicle is perpendicular to the tangent, leaving only the normal component.

$$
\mathbf{p} = \mathbf{r}(s) + d\mathbf{n}(s), \qquad d = \mathbf{n}^T(\mathbf{p} - \mathbf{r}(s)) \qquad (2)
$$

The left equation also converts $(s, d)$ back into $(x, y)$.

**Step 3. Find the closest point.** Write the orthogonality condition as an equation and solve it with Newton's method.

$$
f(s) = \mathbf{t}^T(\mathbf{p} - \mathbf{r}(s)) = 0, \qquad s \leftarrow s + \frac{f(s)}{1 - \kappa d} \qquad (3)
$$

The denominator comes from differentiating $f$. As we move along the path, the frame rotates with it, so $\mathbf{t}' = \kappa\mathbf{n}$ and $\mathbf{n}' = -\kappa\mathbf{t}$, giving $f'(s) = -(1 - \kappa d)$.

**Step 4. Transform the velocity.** Differentiate Eq. (2) with respect to time.

$$
\dot{\mathbf{p}} = (1 - \kappa d)\dot{s}\mathbf{t} + \dot{d}\mathbf{n} \qquad (4)
$$

Since the vehicle's velocity is tilted by $\theta_e$ relative to the path, its tangent component is $v\cos\theta_e$ and its normal component is $v\sin\theta_e$.

$$
\dot{s} = \frac{v\cos\theta_e}{1 - \kappa d}, \qquad
\dot{d} = v\sin\theta_e, \qquad
\dot{\theta}_e = \frac{v}{L}\tan\delta - \kappa\dot{s} \qquad (5)
$$

The last equation subtracts the path's rotation rate from the [vehicle's yaw rate](../../01_vehicle_models/01_kinematic_bicycle/README.en.md). When $d$, $\theta_e$, and $\delta$ are small, Eq. (5) simplifies to $\dot{d} = v\theta_e$ and $\dot{\theta}_e = v\delta/L - v\kappa$. This is the exact model used by [LQR](../../02_control/04_lqr/README.en.md) and [MPC](../../02_control/05_mpc/README.en.md).

## 4. Analysis and Predictions

In practice, a path is a discrete list of waypoints spaced by $h$. Taking a circle of radius $R$ as an example, the maximum error in $s$ depends on the projection method.

$$
\text{Nearest point: } \frac{h}{2}, \qquad \text{Chord projection: } \frac{|d|h}{2R} \qquad (6)
$$

The nearest-point method ignores positions between waypoints. Chord projection projects onto the line segments connecting waypoints; the segment direction differs from the true tangent by up to $h/(2R)$, and that difference is amplified by the offset $d$.

In addition, $1 - \kappa d$ appears in both Eq. (3) and Eq. (5). As the vehicle approaches the center of curvature, this factor approaches zero.

$$
\Delta s = \frac{\Delta p}{1 - \kappa d} \qquad (7)
$$

> **Predictions**
> 1. The maximum error in $s$ is $h/2$ for nearest-point lookup and $|d|h/(2R)$ for chord projection.
> 2. When driving parallel to a curve on the inside, $s$ grows faster than the vehicle's actual speed.
> 3. Near the center of curvature, small position noise is amplified in $s$ by the factor in Eq. (7).

## 5. Implementation

The core implementation is in [frenet.py](frenet.py). Starting from the nearest waypoint, it iterates Eq. (3).

```python
along = np.cos(yaw) * (x - rx) + np.sin(yaw) * (y - ry)                  # f(s)
d = -np.sin(yaw) * (x - rx) + np.cos(yaw) * (y - ry)                     # Eq. (2)
s += along / (1.0 - np.interp(s, path.s, path.curvature) * d)            # Eq. (3)
```

The inverse conversion directly uses the left-hand side of Eq. (2).

```python
return float(x - d * np.sin(yaw)), float(y + d * np.cos(yaw))
```

## 6. Experiments

A circular path with an exact analytical ground truth was used. The full tables are available in [results/tables.md](results/tables.md).

### 6.1 Which Projection Should Be Used?

![Waypoint spacing and error](results/spacing.png)

**Setup**: R = 50 m, d = 5 m, maximum error over 2,000 random positions

| h [m] | Nearest Point Pred. / Meas. [m] | Chord Proj. Pred. / Meas. [m] | Newton Meas. [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.050 / 0.050 | 0.005 / 0.005 | 7.1e-09 |
| 0.5 | 0.250 / 0.250 | 0.025 / 0.025 | 8.9e-07 |
| 2 | 1.000 / 1.000 | 0.100 / 0.100 | 5.7e-05 |

Prediction 1 holds. The code in the control chapters uses the simplest nearest-point lookup: because the waypoint spacing is 0.1 m, the error in $s$ is at most 5 cm, and the lateral offset $d$ used by the controller is much less sensitive to errors in $s$.

### 6.2 The Inner Lane Is Faster

**Setup**: Left turn with R = 20 m, v = 10 m/s, driving parallel to the path

| d [m] | Predicted $\dot{s}$ [m/s] | Measured $\dot{s}$ [m/s] |
| ---: | ---: | ---: |
| -10 | 6.67 | 6.67 |
| 0 | 10.00 | 10.00 |
| 10 | 20.00 | 20.00 |
| 15 | 40.00 | 40.00 |

Prediction 2 holds. The speedometer reads 10 m/s in all cases, yet $\dot{s}$ becomes up to 4 times faster. When planning in Frenet coordinates, $\dot{s}$ must not be mistaken for the vehicle's actual speed.

### 6.3 Coordinates Break Down at the Center of Curvature

**Setup**: R = 20 m, h = 0.1 m, maximum change in $s$ when perturbing the position by 1 cm in any direction

| d [m] | Predicted [m] | Newton Meas. [m] | Chord Proj. Meas. [m] |
| ---: | ---: | ---: | ---: |
| 0 | 0.010 | 0.010 | 0.010 |
| 10 | 0.020 | 0.020 | 0.060 |
| 18 | 0.100 | 0.100 | 0.190 |
| 19.9 | 2.000 | 2.003 | 2.100 |

Newton matches Prediction 3. At 10 cm away from the center of curvature, 1 cm of localization noise becomes 2 m in $s$.

The reason chord projection shows a larger jump is at the vertices between segments. On the inside of a curve, the projections onto two adjacent segments do not meet continuously, so $s$ jumps by roughly $|d|h/R$ when crossing a vertex (0.05 m at d = 10 m). Because this is a **discontinuity introduced by the discretization**, not sensor noise, it is especially dangerous when differentiating $s$ to estimate speed.

**Takeaway**: The price of straightening the road is $1 - \kappa d$. Near the reference path it is practically free, but it grows rapidly as you move deep into the inside of a sharp curve.

## 7. Limitations

- **Invalid beyond the center of curvature**: When $\kappa d \geq 1$, the solution of Eq. (3) is no longer the closest point.
- **Self-approaching paths**: On U-turns or intersections, multiple closest points can exist. In practice, the search is restricted to a neighborhood around the previous $s$.
- **A rough path produces rough results**: $\theta_r$ and $\kappa$ are the first and second derivatives of the path. Small jitter in map points produces much larger spikes in $\kappa$. [Least squares](../02_least_squares_qp/README.en.md) is used to smooth the path.

## 8. Check Your Understanding

1. On a right-turn path of radius 30 m, a vehicle drives parallel to the path at 3 m to the left of it. Is $\dot{s}$ faster or slower than the vehicle's speed?

<details><summary>Answer</summary>

Slower. Since it is a right turn, $\kappa = -1/30$ and $d = 3$. Then $1 - \kappa d = 1.1$, so $\dot{s} = v/1.1$. On the outside lane, the vehicle must travel a longer distance to cover the same path segment.

</details>

2. On a straight road, which of the three projection methods should be used?

<details><summary>Answer</summary>

Chord projection is sufficient. On a straight line, $R \to \infty$, so the error in Eq. (6) is zero. Nearest-point lookup still leaves an error of $h/2$ even on a straight road.

</details>

## References

**Papers**

1. A. Micaelli, C. Samson, [Trajectory Tracking for Unicycle-Type and Two-Steering-Wheels Mobile Robots](https://inria.hal.science/inria-00074575), INRIA RR-2097, 1993<br>Derivation of the $1 - \kappa d$ term in kinematic equations expressed relative to the projection point.
2. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>Seminal paper applying Frenet coordinates to on-road trajectory planning, including the inverse transformation back to Cartesian coordinates.
3. R. Reiter, A. Nurkanović, J. Frey, M. Diehl, [Frenet-Cartesian Model Representations for Automotive Obstacle Avoidance within Nonlinear MPC](https://doi.org/10.1016/j.ejcon.2023.100847), European Journal of Control, 2023 ([Preprint](https://arxiv.org/abs/2212.13115))<br>Comparison of the strengths and weaknesses of Frenet and Cartesian representations.

**Further Reading**

- Coordinate transformation notes in [chhRobotics](https://github.com/CHH3213/chhRobotics)
