<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Least Squares and QP

> **One-line summary**: Find the point that minimizes a quadratic cost. Without constraints, it is least squares; with linear constraints, it is a QP.
>
> **Full name**: QP = Quadratic Programming
>
> **Abbreviations**: MPC (Model Predictive Control) · KKT (Karush-Kuhn-Tucker, named after the three authors of the optimality conditions for constrained optimization) · QR (matrix decomposition into an orthogonal matrix Q and an upper triangular matrix R) · OSQP (Operator Splitting Quadratic Program, an open-source QP solver)
>
> **Prerequisites**: None · **Run**: From the repository root, run `pip install -e .` followed by `python 00_foundations/02_least_squares_qp/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/least_squares_qp/?lang=en)

![Geometry of QP](../../assets/figures/qp_geometry.svg)

## 1. Intuition

Many problems in autonomous driving share the same structure.

- **Path fitting**: Minimize the discrepancy between measured points and a curve.
- **MPC**: Minimize future tracking errors while respecting steering limits.
- **State estimation**: Find the pose that best matches all sensor measurements.

When the cost is quadratic, the landscape is shaped like a bowl with a single bottom. The blue ellipses in the figure are level contours of that bowl. When constraints are present, we must find the lowest point inside the orange box. Here, a common mistake arises: **cannot we simply find the bottom of the bowl and clip it into the box?**

![Animated example](results/animation.gif)

Projected gradient descent slides along the boundary of the box to reach the optimum. The red square is the point obtained by simply clipping the unconstrained optimum.

## 2. Problem Formulation

- **Input**: Matrix $A$ and vector $\mathbf{b}$ (least squares), or $P, \mathbf{g}$ and lower/upper bounds (QP)
- **Output**: $\mathbf{u}$ that minimizes the cost
- **Assumptions**: Columns of $A$ are linearly independent, and $P$ is symmetric positive definite

| Symbol | Meaning |
| --- | --- |
| $\mathbf{u}$ | Decision variable to find (polynomial coefficients, steering input, etc.) |
| $P, \mathbf{g}$ | Quadratic cost matrix and linear cost vector |
| $\mathbf u_{\min}$, $\mathbf u_{\max}$ | Element-wise lower and upper bounds |
| $c$ | Condition number; ratio between the largest and smallest directional scales |
| $\epsilon$ | Machine epsilon for double-precision floating point, approximately $2.2 \times 10^{-16}$ |

## 3. Derivation

**Step 1. Formulate least squares.** When there are more equations than unknowns, they cannot all be satisfied exactly, so we minimize the sum of squared residuals.

$$
\min_{\mathbf{u}} \lVert A\mathbf{u} - \mathbf{b} \rVert^2 \qquad (1)
$$

**Step 2. Differentiate and set to zero.** At the bottom of the bowl, the gradient is zero.

$$
A^T A\mathbf{u} = A^T\mathbf{b} \qquad (2)
$$

These are the normal equations. A safer approach is to factorize $A = QR$. Since $Q$ preserves lengths, the problem reduces to a small triangular system.

$$
R\mathbf{u} = Q^T\mathbf{b} \qquad (3)
$$

**Step 3. Adding constraints yields a QP.** Expanding Eq. (1) gives a quadratic function corresponding to $P = 2A^T A$ and $\mathbf{g} = -2A^T\mathbf{b}$.

$$
\min_{\mathbf{u}} \frac{1}{2}\mathbf{u}^T P\mathbf{u} + \mathbf{g}^T\mathbf{u}
\quad \text{subject to} \quad \mathbf{u}_{\min} \leq \mathbf{u} \leq \mathbf{u}_{\max} \qquad (4)
$$

**Step 4. Derive optimality conditions.** Let the gradient be $\mathbf{q} = P\mathbf{u} + \mathbf{g}$. For each component, one of the following must hold:

- Strictly inside the box: $q_i = 0$. There is no direction left to descend.
- At the upper bound: $q_i \leq 0$. Descending further would require leaving the box.
- At the lower bound: $q_i \geq 0$. The same applies.

These are the KKT conditions for box constraints. Geometrically, as shown in the figure, it is **the point where a contour is tangent to an edge of the box**.

**Step 5. Solve iteratively.** Take one step downhill, and if the point leaves the box, project it back onto the nearest point inside the box.

$$
\mathbf{u} \leftarrow \text{clip}\left(\mathbf{u} - \alpha(P\mathbf{u} + \mathbf{g})\right), \qquad \alpha = \frac{2}{\lambda_{min} + \lambda_{max}} \qquad (5)
$$

Here $\lambda$ denotes an eigenvalue of $P$. Unlike clipping once at the very end, we clip at every step and continue descending, thereby converging to the solution of Eq. (4).

## 4. Analysis and Predictions

**Normal equations square the condition number.** Since the condition number of $A^T A$ is $c^2$, the scale of numerical error is:

$$
\text{Normal equations: } \epsilon c^2, \qquad \text{QR: } \epsilon c \quad \text{(when residuals are small)} \qquad (6)
$$

**Clipping ignores variable coupling.** With two variables and an unconstrained minimum at $(m_1, m_2)$, if only $u_1$ hits its upper bound $\bar{u}_1$, the optimal value for the remaining $u_2$ is:

$$
u_2 = m_2 + \frac{P_{21}}{P_{22}}(m_1 - \bar{u}_1) \qquad (7)
$$

When $P_{21} \neq 0$, clamping $u_1$ requires adjusting $u_2$ as well. Simple clipping omits this correction.

**Gradient descent is slow in elongated bowls.** The upper bound on the per-iteration error reduction ratio is:

$$
\rho = \frac{c - 1}{c + 1} \qquad (8)
$$

> **Predictions**
> 1. Error grows proportionally to $c^2$ for the normal equations and proportionally to $c$ for QR.
> 2. The more elongated and tilted the bowl, the higher the cost of the clipped solution. For a circular bowl, there is no difference.
> 3. The convergence rate of gradient descent follows Eq. (8).

## 5. Implementation

The core logic is in [qp.py](qp.py).

```python
np.linalg.solve(a.T @ a, a.T @ b)                    # Eq. (2)

q, r = np.linalg.qr(a)
np.linalg.solve(r, q.T @ b)                          # Eq. (3)

u = np.clip(u - step * (p @ u + g), lower, upper)    # Eq. (5), iterate
```

We verified our implementation of Eq. (5) against the open-source solver [OSQP](https://osqp.org).

## 6. Experiments

Full tables are in [results/tables.md](results/tables.md).

### 6.1 Same Equations, Different Accuracy

![Condition number and error](results/conditioning.png)

**Setup**: Fit a 100 m road with polynomials after normalizing $x$ to 0–1; all true coefficients are 1, with no noise

| Degree | $c$ | Normal Eq. Predicted / Measured | QR Predicted / Measured |
| ---: | ---: | ---: | ---: |
| 2 | 2.3e+01 | 1e-13 / 1e-13 | 5e-15 / 3e-15 |
| 4 | 6.8e+02 | 1e-10 / 3e-11 | 2e-13 / 1e-13 |
| 6 | 2.1e+04 | 1e-07 / 4e-08 | 5e-12 / 3e-12 |
| 8 | 6.8e+05 | 1e-04 / 2e-05 | 2e-10 / 3e-11 |

The slope of Prediction 1 matches. Eq. (6) gives an order-of-magnitude bound rather than an exact value, so measured errors are generally slightly smaller. At degree 8, the two methods differ in accuracy by roughly a factor of one million.

There is an even simpler fix. Shifting the range of $x$ from 0–1 to -1–1 drops the degree-8 condition number from 6.8e+05 to 5.4e+02, and reduces the normal equations error from 2e-05 to 2e-11. **Choosing good variable scaling comes before choosing the algorithm.**

### 6.2 Why Clipping Fails

**Setup**: Unconstrained minimum at (2.0, 1.2), box $[-1, 1]^2$, bowl axes tilted by 35 deg while varying the condition number

| $c$ | Clipped Solution | QP Solution | Cost Ratio |
| ---: | ---: | ---: | ---: |
| 1 | (1.00, 1.00) | (1.00, 1.00) | 1.00 |
| 3 | (1.00, 1.00) | (1.00, 0.80) | 1.07 |
| 10 | (1.00, 1.00) | (1.00, 0.60) | 1.80 |
| 30 | (1.00, 1.00) | (1.00, 0.53) | 4.03 |

Prediction 2 holds, and the QP's $u_2$ matches Eq. (7). Costs are compared relative to the unconstrained minimum. Clipping is valid only when the bowl is circular, and at $c = 30$ its cost is 4 times higher. The difference between our implementation and OSQP was at most 3e-12 across all cases.

This is why [MPC](../../02_control/05_mpc/README.en.md) in the control chapter includes steering limits as constraints rather than clipping at the end.

### 6.3 Condition Number and Iteration Count

![Gradient descent convergence](results/convergence.png)

| $c$ | Predicted $\rho$ | Measured $\rho$ |
| ---: | ---: | ---: |
| 3 | 0.500 | 0.500 |
| 10 | 0.818 | 0.818 |
| 100 | 0.980 | 0.980 |

Prediction 3 holds. When $c = 100$, reducing the error by a factor of 10 takes about 115 iterations. This is why MPC, which must be solved every control cycle, uses dedicated solvers.

**Takeaway**: Clipping is valid only when variables are decoupled, and the condition number governs both accuracy and convergence speed.

## 7. Limitations

- **Sensitive to outliers**: Squaring residuals lets a single bad measurement pull the entire fit. Use robust losses such as Huber loss or remove outliers first.
- **Unique minimum only when convex**: Decisions like "pass on the left or on the right" in obstacle avoidance cannot be expressed as a single QP.
- **Cannot directly solve nonlinear models**: One must repeatedly linearize around the current iterate and solve a sequence of QPs.

## 8. Check Questions

1. If $P$ is a diagonal matrix, is the clipped solution always equal to the QP solution?

<details><summary>Answer</summary>

Yes. When $P$ is diagonal, the cost separates across components so each variable can be solved independently. In Eq. (7), $P_{21} = 0$, so the correction term vanishes. Even if the bowl is elongated, clipping works as long as its axes are aligned with the box edges.

</details>

2. What happens if a problem with condition number $10^8$ is solved via the normal equations?

<details><summary>Answer</summary>

By Eq. (6), the error scale is $2.2 \times 10^{-16} \times 10^{16} \approx 2$, so all significant digits can be lost. With QR, the error scale is around $2 \times 10^{-8}$.

</details>

## References

**Papers**

1. P. Businger, G. H. Golub, [Linear Least Squares Solutions by Householder Transformations](https://doi.org/10.1007/BF01436084), Numerische Mathematik, 1965<br>The foundational paper introducing QR-based least squares without forming the normal equations.
2. B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd, [OSQP: An Operator Splitting Solver for Quadratic Programs](https://doi.org/10.1007/s12532-020-00179-2), Mathematical Programming Computation, 2020 ([Open-access preprint](https://arxiv.org/abs/1711.08013))<br>The iteration scheme and termination criteria of the QP solver used in this repository.
3. S. Boyd, L. Vandenberghe, [Convex Optimization](https://doi.org/10.1017/CBO9780511804441), Cambridge University Press, 2004 ([Open-access PDF](https://web.stanford.edu/~boyd/cvxbook/))<br>The standard textbook covering optimality conditions and convergence rates under constraints.

**Further Reading**

- L. N. Trefethen, D. Bau, *Numerical Linear Algebra*, SIAM, 1997
