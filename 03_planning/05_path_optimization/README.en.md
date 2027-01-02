<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Optimization-Based Path Planning

> **Summary**: Represent the path as a sequence of points and solve for the smoothest shape within the drivable corridor in one shot using QP.
>
> **Abbreviations**: QP (Quadratic Programming) · OSQP (Operator Splitting Quadratic Program, an open-source QP solver) · ST (Station-Time, distance along the path and time) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Least Squares and QP](../../00_foundations/02_least_squares_qp/README.en.md), [Frenet Lattice Planner](../04_frenet_lattice/README.en.md) · **Run**: Run `pip install -e .` from the repository root, then `python 03_planning/05_path_optimization/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/path_optimization/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/05_path_optimization/README.md)

![Corridor and path](../../assets/figures/path_corridor.svg)

## 1. Intuition

Lattice planning chooses from a set of predefined shapes. This time, we do not prescribe the shape. Instead, we place points at regular intervals along the road, specify the lateral range each point can move within, and solve all at once for the positions that form the smoothest curve. It is like placing a flexible ruler between two walls and letting it settle.

Because this problem is a QP, it quickly finds a unique optimal solution. However, you must decide beforehand whether to pass an obstacle on the left or on the right. The key question is: **what does optimization solve for us, and what must a human (or upstream planner) decide?**

![Animated example](results/animation.gif)

The obstacle in the middle moves laterally. The path deforms gradually until, at a certain moment, it jumps entirely to the opposite side.

## 2. Problem Definition

- **Input**: Reference path, lower and upper bounds $l_i, u_i$ at each point, target lateral offset $r_i$
- **Output**: Lateral offset $d_i$ at each point
- **Assumptions**: Heading deviation from the reference path is small, and obstacles are stationary

| Symbol | Meaning |
| --- | --- |
| $h$ | Spacing between points (0.5 m) |
| $N$ | Number of points |
| $w_0, w_2, w_3$ | Weights on lateral offset, second derivative, and third derivative |
| $D_k$ | Finite-difference matrix approximating the $k$-th derivative |
| $\omega$ | Spatial frequency along the reference path (rad/m) |
| $\lambda$ | Wavelength $2\pi/\omega$ |

## 3. Derivation

**Step 1. Express smoothness with derivatives.** When the heading deviation is small, the path curvature is the road curvature plus the second derivative of $d$:

$$
\kappa \approx \kappa_r + d'' \qquad (1)
$$

Therefore, a small $d''$ means using less steering angle, and a small $d'''$ means turning the steering wheel slowly.

**Step 2. Write the cost function.** Derivatives between points are approximated by finite differences; $d''$ is $(d_{i-1} - 2d_i + d_{i+1})/h^2$.

$$
J = h\left( w_0 \lVert d - r \rVert^2 + w_2 \lVert D_2 d \rVert^2 + w_3 \lVert D_3 d \rVert^2 \right) \qquad (2)
$$

**Step 3. Write the constraints.**

$$
l_i \le d_i \le u_i, \qquad |(D_2 d)_i| \le d''_{max} \qquad (3)
$$

**Step 4. Formulate as a QP.** Expanding Eq. (2) into $\frac{1}{2}d^T P d + q^T d$ gives

$$
P = 2h(w_0 I + w_2 D_2^T D_2 + w_3 D_3^T D_3), \qquad q = -2h w_0 r \qquad (4)
$$

When $w_0 > 0$, $P$ is positive definite, so as long as a feasible point exists, the optimal solution is unique. Moreover, since each point only couples with nearby points, $P$ is a banded matrix with nonzeros concentrated near the diagonal.

## 4. Analysis and Predictions

**Smoothing acts as a low-pass filter.** Without constraints and with $w_3 = 0$, the optimality condition is $w_0(d - r) + w_2 d'''' = 0$. Feeding a target $r = \sin(\omega s)$ attenuates the amplitude by the factor

$$
G(\omega) = \frac{1}{1 + (w_2/w_0)\omega^4} \qquad (5)
$$

The half-amplitude wavelength is $\lambda_{1/2} = 2\pi(w_2/w_0)^{1/4}$. You have to increase the weight ratio by 16x just to double this wavelength. Because the point spacing is finite, an exact comparison replaces $\omega$ with $2\sin(\omega h/2)/h$.

**Left/right selection is non-convex.** The average of a path going to the left of an obstacle and one going to the right cuts straight through the obstacle. Thus, with $k$ obstacles, $2^k$ separate QPs must be solved.

> **Predictions**
> 1. The gain follows Eq. (5). When $w_2/w_0 = 200$, the gain drops to half at a wavelength of 23.6 m.
> 2. Computation time scales linearly with the number of points because the matrix is banded.
> 3. The cost varies significantly depending on the left/right passing choice.

## 5. Implementation

In [path_qp.py](path_qp.py), the difference matrices are constructed as sparse matrices and passed to OSQP.

```python
hessian = 2.0 * h * (weights.offset * sparse.eye(n) + weights.second * second.T @ second
                     + weights.third * third.T @ third)                               # Eq. (4)
constraints = sparse.vstack([sparse.eye(n), h**2 * second], format="csc")             # Eq. (3)
```

The second constraint is multiplied by $h^2$ to keep the row magnitudes comparable across rows. First-order methods like OSQP converge slowly when row scales differ widely.

Vehicle length is accounted for by extending the corridor 2.7 m forward: when the rear axle is 2.7 m ahead of an obstacle, the front of the vehicle is already alongside it.

## 6. Experiments

**Conditions**: Spacing 0.5 m, $(w_0, w_2, w_3) = (1, 200, 2000)$, $d''_{max}$ = 0.1 1/m. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Nature of Smoothing

![Smoothing](results/smoothing.png)

Sinusoids were fed in with no constraints and $w_3 = 0$.

| Wavelength [m] | Predicted gain | Measured gain |
| ---: | ---: | ---: |
| 10 | 0.0316 | 0.0316 |
| 20 | 0.3401 | 0.3401 |
| 25 | 0.5568 | 0.5568 |
| 40 | 0.8916 | 0.8916 |
| 80 | 0.9924 | 0.9924 |

Prediction 1 matches to four decimal places. Using this formula, you do not have to guess the weights by intuition: pick the wavelength of oscillations you want to suppress first, then compute $w_2/w_0$ in reverse.

### 6.2 Left/Right Selection

![Left/right selection](results/sides.png)

All 8 combinations were solved on the same road as in [Lattice](../04_frenet_lattice/README.en.md).

| Passing sides | Cost | Max lateral offset [m] |
| --- | ---: | ---: |
| Right-Left-Right | **161.5** | 2.14 |
| Left-Left-Right | 242.6 | 3.26 |
| Right-Left-Left | 259.0 | 3.37 |
| Right-Right-Right | 290.6 | 3.60 |
| Left-Left-Left | 340.1 | 3.37 |
| Left-Right-Right | 374.4 | 3.60 |
| Right-Right-Left | 390.8 | 3.60 |
| Left-Right-Left | 474.6 | 3.60 |

Prediction 3 holds. The worst choice costs 2.9 times as much as the best choice. All 8 are **optimal solutions** within their respective QPs. Even when the solver reports "optimal," that only applies within the given corridor.

On this road, picking the side requiring smaller avoidance at each obstacle was also globally best, because the obstacles are spaced far apart (~40 m). When obstacles are close together, an earlier choice changes the cost of later ones, so this greedy heuristic may fail.

### 6.3 Computation Time

| Number of points | Time [ms] |
| ---: | ---: |
| 200 | 6.9 |
| 400 | 7.8 |
| 800 | 9.3 |
| 1600 | 12.8 |
| 3200 | 19.8 |

Prediction 2 holds once a fixed overhead is included. The results lie close to the line $6 + 0.0043N$ ms. For typical problems with a few hundred points, the fixed setup cost of preparing the solver exceeds the actual solve time.

**Takeaway**: QP solves smoothness within a given corridor to perfection, but it does not decide which corridor to take.

## 7. Limitations

- **Combinatorial explosion**: With 10 obstacles there are 1024 combinations. Real systems pick the corridor first using dynamic programming or a lattice.
- **Handles path only, not speed**: It is standard practice to follow this with a speed optimization solving $s(t)$ in the same manner.
- **Eq. (1) is an approximation**: Error grows when the lateral offset is large or the road curvature is high.
- **Unaware of time**: When obstacles move, you also need to decide when to pass them. [ST Graph Speed Planning](../07_speed_planning/README.en.md) applies the same structure to the time dimension.

## 8. Check Questions

1. To attenuate an oscillation of wavelength 10 m to 1/10 or less, what is the minimum required value of $w_2/w_0$?

<details><summary>Answer</summary>

We need $1 + (w_2/w_0)\omega^4 \ge 10$. Since $\omega = 2\pi/10 = 0.628$, $w_2/w_0 \ge 9/0.156 \approx 58$.

</details>

2. What goes wrong if we set $w_0 = 0$?

<details><summary>Answer</summary>

Any straight line $d = a + bs$ has zero second and third derivatives, giving zero cost. As long as the constraints are not active, all such straight lines are equally good, so the solution is not unique.

</details>

## References

**Papers**

1. Y. Zhang, H. Sun, J. Zhou, J. Pan, J. Hu, J. Miao, [Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform](https://doi.org/10.1109/IV47402.2020.9304787), IEEE Intelligent Vehicles Symposium, 2020 ([Open access](https://arxiv.org/abs/2112.02132))<br>The core paper on solving path planning inside a corridor via QP.
2. P. Bender, Ö. Ş. Taş, J. Ziegler, C. Stiller, [The Combinatorial Aspect of Motion Planning: Maneuver Variants in Structured Environments](https://doi.org/10.1109/IVS.2015.7225909), IEEE Intelligent Vehicles Symposium, 2015 ([Open access](https://publikationen.bibliothek.kit.edu/1000135905))<br>Explains why choosing left vs. right is a separate combinatorial problem.
3. H. Fan et al., [Baidu Apollo EM Motion Planner](https://arxiv.org/abs/1807.08048), arXiv, 2018<br>The two-stage architecture that selects which side to pass first and refines the path with QP.

**Further Reading**

- B. Stellato et al., *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
