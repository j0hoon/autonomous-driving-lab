<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kalman Filter

> **One-Line Summary**: Combines predictions and measurements inversely proportional to their uncertainties, while also computing how certain the resulting estimate is.
>
> **Etymology**: Named after its creator, Rudolf E. Kálmán.
>
> **Abbreviations**: GPS (Global Positioning System) · NEES (Normalized Estimation Error Squared) · RMSE (Root Mean Square Error) · EKF (Extended Kalman Filter) · UKF (Unscented Kalman Filter) · NIS (Normalized Innovation Squared) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Least Squares and QP](../../00_foundations/02_least_squares_qp/README.en.md) · **Run**: From the repository root, run `pip install -e .` and then `python 04_estimation/01_kalman_filter/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/kalman_filter/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/04_estimation/01_kalman_filter/README.md)

![Combining Prediction and Measurement](../../assets/figures/kalman_update.svg)

## 1. Intuition

GPS jumps around by 1.5 m. On the other hand, a prediction like "1 second ago it was here moving at 10 m/s" is smooth, yet drifts over time. Both are plausible, and both are wrong.

The Kalman filter takes a weighted average of the two, giving more weight to whichever is more certain. The result is more certain than either one alone.

There is a catch: **a human must tell the filter** how certain each source is. The core question is: **what happens when we specify the wrong uncertainty, and how can we detect it?**

![Animated Example](results/animation.gif)

Three filters observe the same drive. The vertical line is the true position. The top filter shows high confidence with a narrow distribution, yet frequently misses by a wide margin.

## 2. Problem Formulation

- **Inputs**: Previous state estimate and covariance, new measurement $z$, noise magnitudes $Q, R$
- **Outputs**: Updated state estimate $\hat{x}$ and covariance $P$
- **Assumptions**: The model is linear, and the noises are zero-mean Gaussian and mutually independent

| Symbol | Meaning |
| --- | --- |
| $x$ | State: position and velocity |
| $F, Q$ | Motion model and its process noise covariance |
| $H, R$ | Measurement model and its measurement noise covariance |
| $P$ | Estimation error covariance (as believed by the filter) |
| $K$ | Kalman gain |
| $T$ | Time step (0.1 s) |
| $\sigma_a, \sigma_z$ | Acceleration noise (1 m/s²), GPS noise (1.5 m) |

## 3. Derivation

**Step 1. Predict.** Advancing one step with the model spreads the existing error through $F$ and adds new process noise.

$$
x^- = F\hat{x}, \qquad P^- = FPF^T + Q \qquad (1)
$$

**Step 2. Combine with the measurement.** Correct the prediction by the difference between the measurement and the predicted measurement, scaled by the gain $K$.

$$
\hat{x} = x^- + K(z - Hx^-) \qquad (2)
$$

The new error is the sum of the prediction error scaled by $(I - KH)$ and the measurement noise scaled by $K$. Since the two are independent,

$$
P = (I - KH)P^-(I - KH)^T + KRK^T \qquad (3)
$$

**Step 3. Choose the gain.** Differentiating the trace of $P$—the expected squared error—with respect to $K$ and setting it to zero yields

$$
K = P^-H^T(HP^-H^T + R)^{-1} \qquad (4)
$$

Eq. (3) holds even when $K$ is not optimal. We use this property in Section 4.

**Step 4. Apply to a vehicle.** Assuming acceleration is constant over one step and varies randomly from step to step,

$$
F = \begin{bmatrix} 1 & T \\
0 & 1 \end{bmatrix}, \qquad Q = \sigma_a^2 \begin{bmatrix} T^4/4 & T^3/2 \\
T^3/2 & T^2 \end{bmatrix} \qquad (5)
$$

## 4. Analysis and Predictions

**The gain is determined without looking at the data.** Eqs. (1), (3), and (4) do not contain the measurement $z$. Therefore, $K$ converges to a constant determined solely by the noise ratio. For this model, there is a closed-form expression:

$$
\Lambda = \frac{\sigma_a T^2}{\sigma_z}, \qquad \rho = \frac{4 + \Lambda - \sqrt{8\Lambda + \Lambda^2}}{4}, \qquad \alpha = 1 - \rho^2, \qquad \beta = 2(2 - \alpha) - 4\sqrt{1 - \alpha} \qquad (6)
$$

The position gain is $\alpha$, the velocity gain is $\beta/T$, and the standard deviation of the position error is $\sigma_z\sqrt{\alpha}$.

**Consistency is measured by NEES.** It divides the error $e$ by the covariance believed by the filter:

$$
\epsilon = e^T P^{-1} e, \qquad E[\epsilon] = \text{tr}(P^{-1}P_{real}) \qquad (7)
$$

When the filter's believed $P$ matches the true error covariance $P_{real}$, the expectation equals the state dimension $n$. If it is larger than $n$, the filter is **overconfident**; if smaller, **underconfident**. When $Q$ is misspecified, $P_{real}$ can be computed by iterating Eqs. (1) and (3) using the resulting $K$ and the true $Q$.

> **Predictions**
> 1. The position gain converges to 0.109 and the position error to 0.495 m—one third of using GPS alone.
> 2. Underestimating the noise is far more dangerous than overestimating it.
> 3. Assuming 0.3× the true noise increases RMSE by 1.4×, but increases NEES by 6×.

## 5. Implementation

This covers nearly the entirety of [kalman.py](kalman.py).

```python
def predict(x, P, F, Q):
    return F @ x, F @ P @ F.T + Q                                   # Eq. (1)

def update(x, P, z, H, R):
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T                                 # Eq. (4)
    residual = np.eye(len(P)) - K @ H
    return x + K @ (z - H @ x), residual @ P @ residual.T + K @ R @ K.T    # Eqs. (2), (3)
```

Many implementations write the covariance update in the shorter form $(I - KH)P^-$. The longer form in Eq. (3) better preserves symmetry and positive definiteness even as rounding errors accumulate.

## 6. Experiments

**Setup**: 200 runs of 60-second drives; the first 20 seconds were excluded from statistics. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Is the Gain Really Fixed?

![Gain](results/gain.png)

| Quantity | Predicted | Measured |
| --- | ---: | ---: |
| Position gain | 0.1090 | 0.1090 |
| Velocity gain [1/s] | 0.0629 | 0.0629 |
| Position error std [m] | 0.495 | 0.496 |
| Fraction within $2\sigma$ | 0.954 | 0.953 |

Prediction 1 holds. The uncertainty reported by the filter also matches reality.

### 6.2 When Noise Is Misspecified

![Consistency](results/consistency.png)

The GPS noise was given accurately, and only the acceleration noise was misspecified.

| Assumed / True | Predicted RMSE [m] | Measured RMSE [m] | Predicted NEES | Measured NEES |
| ---: | ---: | ---: | ---: | ---: |
| 0.03 | 3.505 | 3.722 | 1109 | 1204 |
| 0.1 | 1.429 | 1.495 | 100.6 | 106.6 |
| 0.3 | 0.690 | 0.705 | 12.03 | 12.28 |
| **1** | **0.495** | **0.496** | **2.00** | **1.99** |
| 3 | 0.571 | 0.569 | 1.13 | 1.12 |
| 10 | 0.740 | 0.738 | 1.06 | 1.05 |
| 30 | 0.930 | 0.930 | 1.08 | 1.08 |

Predictions 2 and 3 hold. Overestimating the noise by 3× worsens RMSE by only 15%, whereas underestimating it by 0.1× degrades performance to roughly using raw GPS without a filter. At 0.03×, the measured RMSE is 6% higher than predicted, likely because the gain is so small that the initial velocity error persists past 20 seconds.

The crucial point is that the two curves have different shapes. RMSE changes gradually, whereas NEES shoots up sharply. At 0.3×, an error of 0.7 m looks plausible on its own. NEES reveals that the filter **believes its error is 2.5× smaller than it actually is**. A planner receiving such an estimate will leave safety margins that are far too small.

**Takeaway**: A filter's output is not a single estimate, but a pair of estimate and uncertainty. RMSE checks only the former; NEES checks both together.

## 7. Limitations

- **Requires linearity**: It breaks down as soon as heading angle enters the model. [EKF and UKF](../02_ekf_ukf/README.en.md) address this problem.
- **Sensitive to outliers**: Under a Gaussian assumption, a 10 m GPS jump is treated as virtually impossible, so when one occurs, the filter trusts it and gets pulled away.
- **NEES requires ground truth**: On a real vehicle there is no ground truth, so NIS is used instead to apply the same consistency test to the innovation between measurement and prediction.
- **Knows only one motion model**: When a car driving straight makes a turn, the filter lags behind significantly. Using multiple models together is covered in [Tracking Other Vehicles](../../06_prediction/01_imm/README.en.md).

## 8. Review Questions

1. If both the GPS noise and the acceleration noise are overestimated by a factor of 2, what happens to the state estimate?

<details><summary>Answer</summary>

In Eq. (6), $\Lambda$ is a ratio, so it remains unchanged. Neither the gain nor the state estimate changes. Instead, $P$ becomes 4× larger, so NEES becomes 1/4 of its previous value.

</details>

2. If the average NEES is exactly 2, can we say the filter is accurate?

<details><summary>Answer</summary>

No. It only means the filter is honest. Even if the error is large, NEES equals 2 as long as the filter reports that the error is large. Accuracy must be checked separately with RMSE.

</details>

## References

**Papers**

1. R. E. Kalman, [A New Approach to Linear Filtering and Prediction Problems](https://doi.org/10.1115/1.3662552), Journal of Basic Engineering, 1960<br>The original Kalman filter paper.
2. Y. Bar-Shalom, X.-R. Li, T. Kirubarajan, [Estimation with Applications to Tracking and Navigation](https://doi.org/10.1002/0471221279), Wiley, 2001<br>Standard reference on steady-state gain and NEES/NIS consistency tests.
3. Z. Chen, C. Heckman, S. Julier, N. Ahmed, [Weak in the NEES?: Auto-Tuning Kalman Filters with Bayesian Optimization](https://doi.org/10.23919/ICIF.2018.8454982), FUSION, 2018 ([Preprint](https://arxiv.org/abs/1807.08855))<br>A method for detecting and correcting misspecified noise covariances using NEES.

**Further Reading**

- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python): A Kalman filter book built from intuition up.
