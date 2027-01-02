<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# MPC

> **One-line summary**: Predict future motion to plan the optimal steering sequence within limits, execute only the first command, and replan.
>
> **Name**: MPC = Model Predictive Control
>
> **Abbreviations**: LQR (Linear Quadratic Regulator) · QP (Quadratic Programming) · OSQP (Operator Splitting Quadratic Program, an open-source QP solver) · RMS (Root Mean Square) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [LQR](../04_lqr/README.en.md), [Least Squares and QP](../../00_foundations/02_least_squares_qp/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 02_control/05_mpc/run.py`
>
> **Try it**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/mpc/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/05_mpc/README.md)

![MPC prediction horizon](../../assets/figures/mpc_horizon.svg)

## 1. Intuition

When playing chess, you look several moves ahead, play one move, observe your opponent's response, and think again. Model Predictive Control (MPC) works the same way.

1. Plan a steering sequence for the next 1.5 seconds.
2. Execute only the first 0.05 seconds.
3. Replan from the newly measured state.

LQR also minimized a cost function. The central question of this topic is simple: **What do we gain in return for the cost of recomputing at every step?**

![Animated example](results/animation.gif)

Starting 3 m off the path, only the MPC that knows the steering rate limit recovers back onto the path.

## 2. Problem Formulation

- **Inputs**: Error state $\mathbf{x} = [e, \theta_e, \delta]^T$, **upcoming path curvature** $\kappa_0, \dots, \kappa_{N-1}$
- **Output**: Steering command $u_0$
- **Assumptions**: Errors are small enough for a linear model to hold, and speed is constant

| Symbol | Meaning |
| --- | --- |
| $N$ | Number of steps in the prediction horizon (one step equals the 0.05 s control period) |
| $u_k$ | $k$-th steering command |
| $\mathbf{U}, \mathbf{X}$ | Stacked vectors of commands and predicted states over the entire horizon |
| $A, B, D$ | Discrete-time matrices for state, input, and curvature |
| $q, r$ | Weights on lateral error and input |
| $\delta_{ff}$ | Steering angle required by curvature, $\arctan(L\kappa)$ |
| $\tau, \dot{\delta}_{max}$ | Steering time constant, steering rate limit |

## 3. Mathematical Derivation

**Step 1. Predict the future.** Add curvature to the same model used in LQR.

$$
\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k + D\kappa_k \qquad (1)
$$

Repeating and stacking this equation $N$ times turns the entire future trajectory into a linear function of the current state and commands.

$$
\mathbf{X} = F\mathbf{x}_0 + G\mathbf{U} + H\boldsymbol{\kappa} \qquad (2)
$$

**Step 2. Define the cost.** Evaluate the same cost as LQR over a finite horizon. Steering is penalized relative to $\delta_{ff}$—the angle the road requires—rather than 0.

$$
J = \sum_{k=1}^{N} \left(q e_k^2 + \theta_{e,k}^2\right) + r\sum_{k=0}^{N-1} \left(u_k - \delta_{ff,k}\right)^2 \qquad (3)
$$

**Step 3. Add physical limits as constraints.** The steering angle cannot exceed $\delta_{max}$. In addition, since the actuator rate is $(u - \delta)/\tau$, the steering rate limit restricts how far the command can lead the current steering angle.

$$
|u_k| \le \delta_{max}, \qquad |u_k - \delta_k| \le \tau\dot{\delta}_{max} \qquad (4)
$$

**Step 4. Solve as a QP.** Substituting Equation (2) into (3) makes the cost quadratic in $\mathbf{U}$ and the constraints linear. Such a problem is called a [quadratic program (QP)](../../00_foundations/02_least_squares_qp/README.en.md), for which the global optimum can always be found quickly.

$$
\min_{\mathbf{U}} \frac{1}{2}\mathbf{U}^T P \mathbf{U} + \mathbf{g}^T\mathbf{U} \quad \text{s.t.} \quad \mathbf{l} \le C\mathbf{U} \le \mathbf{h} \qquad (5)
$$

## 4. Analysis and Predictions

When the constraints in Equation (4) are inactive, MPC is simply finite-horizon LQR. As the horizon grows, Equation (3) approaches LQR's infinite-horizon cost, so **the gain on the first command converges to the LQR gain.**

Therefore, differences arise only in two places:

- **Curvature preview**: LQR only sees the current curvature, whereas MPC sees upcoming curvature ahead.
- **Constraints**: Knowing in advance that a limit will be hit allows the plan to allocate time to unwind the steering wheel.

> **Predictions**
> 1. Increasing $N$ makes the MPC gain converge to the LQR gain.
> 2. Even with the same gain, MPC achieves smaller error on curves.
> 3. Even from large initial errors where LQR fails, MPC with a steering rate constraint recovers.

## 5. Implementation

The core implementation is in [mpc.py](mpc.py). The QP is solved with the open-source solver [OSQP](https://osqp.org). Constant matrices are built once at initialization, and only vectors are updated during driving.

```python
drift = self.free @ x + self.from_curvature @ curvature                            # U = 0 term in Eq. (2)
steer_ref = np.arctan(self.params.wheelbase * curvature)
lower, upper = self.bounds(state.steer)                                            # Eq. (4)
self.solver.update(q=self.weighted_input @ drift - self.r * steer_ref, l=lower, u=upper)
result = self.solver.solve()                                                       # Eq. (5)
```

At the end, only `result.x[0]`, the first command, is returned.

## 6. Experiments

**Conditions**: Wheelbase 2.7 m, $\tau$ = 0.2 s, steering angle limit 35 deg, steering rate limit 60 deg/s, control period 0.05 s, v = 10 m/s. Full tables are in [results/tables.md](results/tables.md).

### 6.1 How Far Ahead Should It Look?

![Prediction horizon](results/horizon.png)

With $q = r = 1$, only $N$ was varied. The closer the maximum eigenvalue magnitude is to 1, the more slowly the error decays.

| N | Horizon [s] | Diff from LQR Gain [%] | Max Eigenvalue Magnitude | S-Curve Lateral Error RMS [m] | Mean Compute Time [ms] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 0.15 | 92.21 | 0.992 | 0.0529 | 0.14 |
| 5 | 0.25 | 70.55 | 0.971 | 0.0112 | 0.15 |
| 10 | 0.5 | 8.24 | 0.865 | 0.0021 | 0.15 |
| 30 | 1.5 | 0.02 | 0.845 | 0.0018 | 0.19 |
| 50 | 2.5 | 0.00 | 0.845 | 0.0018 | 0.28 |
| LQR | - | 0 | 0.845 | 0.0045 | 0.04 |

Prediction 1 holds. Looking 1.5 seconds ahead reduces the gain difference to 0.02%. Prediction 2 also holds. Even at $N$ = 30, where the gain is virtually identical, the S-curve error is 40% of LQR's. This entire difference comes from curvature preview.

Conversely, looking only 0.15 seconds ahead ends the horizon before steering has time to move the car, so the controller barely does anything.

### 6.2 What Changes When Constraints Are Known?

![Effect of constraints](results/constraints.png)

With all three controllers sharing weights $q$ = 10 and $r$ = 1, the initial error on a straight road was increased. Table values are lateral error RMS [m].

| Initial Error [m] | LQR | MPC (Steer Angle Constraint Only) | MPC (Steer Angle & Rate Constraints) |
| ---: | ---: | ---: | ---: |
| 0.5 | 0.071 | 0.071 | 0.068 |
| 1 | Failed | Failed | 0.150 |
| 2 | Failed | Failed | 0.336 |
| 3 | Failed | Failed | 0.536 |

Prediction 3 holds. The difference is visible in the right plot. The constraint-aware MPC (blue) begins unwinding the steering wheel when the steering angle reaches 16 deg. The other two keep turning further and miss the window to unwind.

The middle column is especially important. **Simply using MPC does not make a system safe.** The limits that are actually hit must be included in the model for it to work. Even the first MPC in this repository failed in the exact same way because it lacked the steering rate constraint.

**Summary**: Computation takes roughly 5x longer than LQR, yet at 0.2 ms it is tiny compared to the 50 ms control period. In return, you gain preview and constraint handling.

## 7. Limitations

- **Only as smart as the model**: Limits or delays missing from the model cannot be avoided. The middle column of Section 6.2 illustrates this.
- **Linear model**: When errors are very large or speed varies, nonlinear MPC or relinearization at each step is required.
- **Infeasibility is possible**: Adding state constraints such as obstacle avoidance can leave the QP with no feasible solution. Here, only input constraints exist, so holding the current steering angle is always feasible.
- **Unaware of collisions**: It will follow the path even if there is a wall ahead. Stopping in time before it is too late is handled by the [Safety Filter](../07_safety_filter/README.en.md).

## 8. Check Your Understanding

1. When the steering rate limit is 60 deg/s and $\tau$ = 0.2 s, by at most how many degrees can the steering command lead the current steering angle?

<details><summary>Answer</summary>

From Equation (4), $\tau\dot{\delta}_{max} = 0.2 \times 60 = 12$ deg.

</details>

2. Given that we already have a plan for the entire horizon, why do we apply only the first command and discard the rest?

<details><summary>Answer</summary>

The model differs slightly from reality and disturbances are present. Replanning from newly measured states at every step prevents errors from accumulating. This repetition turns planning into feedback control.

</details>

## References

**Papers**

1. J. Richalet, A. Rault, J. L. Testud, J. Papon, [Model Predictive Heuristic Control](https://doi.org/10.1016/0005-1098%2878%2990001-8), Automatica, 1978<br>Early foundational paper introducing the idea of a prediction model and receding horizon.
2. P. Falcone, F. Borrelli, J. Asgari, H. E. Tseng, D. Hrovat, [Predictive Active Steering Control for Autonomous Vehicle Systems](https://doi.org/10.1109/TCST.2007.894653), IEEE Transactions on Control Systems Technology, 2007<br>Representative paper on vehicle MPC incorporating steering angle and steering rate constraints.
3. J. B. Rawlings, D. Q. Mayne, M. M. Diehl, [Model Predictive Control: Theory, Computation, and Design, 2nd ed.](https://sites.engineering.ucsb.edu/~jbraw/mpc/), Nob Hill Publishing, 2017<br>Standard textbook covering prediction horizons, stability, and QP formulation (freely available).

**Further Reading**

- B. Stellato et al., *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
- [MPCC](https://github.com/alexliniger/MPCC): An extension to nonlinear MPC for racing
