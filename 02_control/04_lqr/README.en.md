<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# LQR

> **One-line summary**: Assign costs to both tracking error and steering effort, and compute the feedback gain that minimizes the total cost.
>
> **Full name**: LQR = Linear Quadratic Regulator
>
> **Abbreviations**: PID (Proportional-Integral-Derivative) · DARE (Discrete Algebraic Riccati Equation) · MPC (Model Predictive Control) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [PID](../01_pid/README.en.md), [Frenet Frame](../../00_foundations/01_frenet/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 02_control/04_lqr/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/lqr/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/04_lqr/README.md)

![LQR error state](../../assets/figures/lqr_error_state.svg)

## 1. Intuition

In PID, we chose the gains directly. LQR flips the question. Instead of asking "What should the gains be?", you decide **"What do I dislike, and how much?"**

- If you dislike drifting off the path, increase the error weight $q$.
- If you dislike turning the steering wheel excessively, increase the steering weight $r$.

Mathematics then computes the optimal gain for you. The central question of this topic is simple: **How far can we trust the word "optimal"?**

![Animation example](results/animation.gif)

The vehicle starts 2 m off the path. The top case, which penalizes steering very lightly, issues commands faster than the steering actuator can follow and leaves the path.

## 2. Problem Definition

- **Input**: Error state $\mathbf{x} = [e, \theta_e, \delta]^T$, path curvature $\kappa$
- **Output**: Steering command $u$
- **Assumptions**: Errors are small enough for a linear model to hold, speed is constant, and **there are no limits on steering**

| Symbol | Meaning |
| --- | --- |
| $u$ | Steering command (the actual steering angle $\delta$ follows it with a lag) |
| $A, B$ | Discrete-time state matrix and input matrix |
| $Q, r$ | State weight matrix and input weight |
| $K = [K_1, K_2, K_3]$ | Feedback gain |
| $\kappa$ | Path curvature |
| $\tau$ | Time constant of the steering actuator |

## 3. Derivation

**Step 1. Write the error dynamics as a linear model.** The first two equations are obtained by linearizing Eq. (5) of [Frenet Frame](../../00_foundations/01_frenet/README.en.md) around small errors. Including the steering lag in the state is essential.

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = \frac{v}{L}\delta - v\kappa, \qquad \dot{\delta} = \frac{u - \delta}{\tau} \qquad (1)
$$

Assuming $u$ is held constant over each control step and discretizing exactly gives $\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k$ (for a straight road).

**Step 2. Define the cost.**

$$
J = \sum_{k=0}^{\infty} \left(\mathbf{x}_k^T Q \mathbf{x}_k + r u_k^2\right) \qquad (2)
$$

**Step 3. Express the remaining cost as a quadratic form.** Letting $\mathbf{x}^T P \mathbf{x}$ be the minimum cost starting from state $\mathbf{x}$, the sum of the current step's cost and the minimum cost from the next state onward must be minimized. Differentiating with respect to $u$ and setting it to zero yields the optimal input.

$$
u = -K\mathbf{x}, \qquad K = (r + B^T P B)^{-1} B^T P A \qquad (3)
$$

Substituting this back gives the Discrete Algebraic Riccati Equation (DARE) for $P$.

$$
P = Q + A^T P A - A^T P B (r + B^T P B)^{-1} B^T P A \qquad (4)
$$

**Step 4. Account for curvature in advance.** On a curve, a nonzero steering angle is required even when the tracking error is zero. Add this value as feedforward, and redefine $\delta$ in the state as the deviation from it.

$$
u = \delta_{ff} - K \begin{bmatrix} e \\
\theta_e \\
\delta - \delta_{ff} \end{bmatrix}, \qquad \delta_{ff} = \arctan(L\kappa) \qquad (5)
$$

## 4. Analysis and Predictions

**Without feedforward**, on a circle of radius $R$, the controller must generate $\delta = u = \arctan(L/R)$ purely from error. Since $\theta_e = 0$,

$$
e_{ss} = -\frac{(1 + K_3)\arctan(L/R)}{K_1} \qquad (6)
$$

**Steering has a rate limit.** Because the actuator tries to move at rate $(u - \delta)/\tau$, the initial error at which it begins hitting the limit $\dot{\delta}_{max}$ is

$$
e_{sat} = \frac{\tau \dot{\delta}_{max}}{K_1} \qquad (7)
$$

For errors larger than this, the model in Eq. (1) is no longer valid, and neither the optimality nor the stability of LQR is guaranteed.

> **Predictions**
> 1. Without feedforward, the vehicle drifts outward by the amount in Eq. (6); with feedforward, the steady-state error disappears.
> 2. Decreasing $r$ to increase the gain causes saturation to begin at smaller initial errors.
> 3. Consequently, larger gains fail to recover from smaller initial errors.

## 5. Implementation

The core logic is in [lqr.py](lqr.py). SciPy solves Eq. (4).

```python
p = solve_discrete_are(a, b, np.diag([q_lateral, q_heading, 0.0]), np.array([[r]]))   # Eq. (4)
self.gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]                          # Eq. (3)
```

During driving, only a single matrix multiplication is needed.

```python
x = np.array([lateral_error, heading_error, state.steer - feedforward])
return 0.0, float(feedforward - self.gain @ x)                                        # Eq. (5)
```

The model resides in [adlab/lateral_model.py](../../adlab/lateral_model.py) and is shared with MPC.

## 6. Experiments

**Conditions**: wheelbase 2.7 m, $\tau$ = 0.2 s, steering rate limit 60 deg/s, control period 0.05 s, v = 10 m/s, diagonal entries of $Q$ are $(1, 1, 0)$. The complete tables are in [results/tables.md](results/tables.md).

### 6.1 Effect of Feedforward

![Feedforward](results/feedforward.png)

Results from driving around a circle of radius 50 m.

| r | $K_1$ | Predicted: feedback only [m] | Measured: feedback only [m] | Measured: with feedforward [m] |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0.819 | -0.161 | -0.161 | 0.000 |
| 10 | 0.281 | -0.360 | -0.357 | 0.001 |
| 100 | 0.094 | -0.875 | -0.861 | 0.003 |

Prediction 1 holds within 2%. No matter how carefully the cost function is tuned, **steady-state error remains unless curvature is provided.**

### 6.2 Why Large Gains Are Dangerous

![Saturation](results/saturation.png)

On a straight road, we increased the initial lateral error in 0.1 m steps to find the first point where the vehicle failed to return to the path.

| r | $K_1$ | Predicted: saturation onset [m] | Measured: recovery failure onset [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 2.259 | 0.09 | 0.7 |
| 1 | 0.819 | 0.26 | 2.1 |
| 10 | 0.281 | 0.74 | None up to 10 |
| 100 | 0.094 | 2.24 | None up to 10 |

The trends in Predictions 2 and 3 match. However, Eq. (7) only marks where saturation **begins**. In this experiment, actual failure occurred at an error roughly 8 times larger. Brief saturation can be tolerated, but prolonged saturation leaves too little time for the steering wheel to swing back, causing oscillations to grow.

**Takeaway**: LQR's "optimality" holds only in a world without steering limits. The weight $r$ determines not only ride comfort, but also the safety margin.

## 7. Limitations

- **Unaware of constraints**: The failures in Section 6.2 stem directly from this issue. [MPC](../05_mpc/README.en.md) resolves it by embedding constraints directly into the formulation.
- **No lookahead**: Because feedforward only uses the curvature at the current position, it lags by the steering delay.
- **Speed-dependent gains**: Since $A$ and $B$ depend on $v$, practical implementations use a gain-scheduling lookup table indexed by speed.

## 8. Review Questions

1. How does the feedback gain change if both the state weight $Q$ and input weight $r$ are multiplied by 10?

<details><summary>Answer</summary>

It does not change. The total cost in Eq. (2) is simply scaled by 10, so the input that minimizes it remains identical. Only the ratio between the two weights matters.

</details>

2. What problem arises if $\delta$ is removed from the state and only $[e, \theta_e]$ is used?

<details><summary>Answer</summary>

The model assumes that steering commands take effect instantaneously. Applying the large gains computed from such a model to a real vehicle with steering lag can cause oscillations or instability.

</details>

## References

**Papers**

1. R. E. Kalman, [Contributions to the Theory of Optimal Control](https://doi.org/10.1109/9780470544334.ch8), Boletín de la Sociedad Matemática Mexicana, 1960<br>The seminal paper on LQR and the Riccati equation (link points to the IEEE reprint).
2. H. Peng, M. Tomizuka, [Preview Control for Vehicle Lateral Guidance in Highway Automation](https://doi.org/10.1115/1.2899196), Journal of Dynamic Systems, Measurement, and Control, 1993<br>Lateral control using road curvature ahead as feedforward.
3. N. R. Kapania, J. C. Gerdes, [Design of a Feedback-Feedforward Steering Controller for Accurate Path Tracking and Stability at the Limits of Handling](https://doi.org/10.1080/00423114.2015.1055279), Vehicle System Dynamics, 2015<br>Role allocation between feedback and feedforward, and the trade-off between steady-state error and stability.

**Further Reading**

- B. D. O. Anderson, J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice Hall, 1990
- J. M. Snider, *Automatic Steering Methods for Autonomous Automobile Path Tracking*, CMU-RI-TR-09-08, 2009
- LQR steering control example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
