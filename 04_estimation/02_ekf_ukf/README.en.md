<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# EKF and UKF

> **One-line summary**: For a nonlinear model, EKF replaces it with a tangent line, while UKF passes a few representative points directly through it.
>
> **Full name**: EKF = Extended Kalman Filter · UKF = Unscented Kalman Filter
>
> **Abbreviations**: NEES (Normalized Estimation Error Squared) · ESKF (Error-State Kalman Filter) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kalman Filter](../01_kalman_filter/README.en.md), [Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md) · **Run**: from the repo root, `pip install -e .` then `python 04_estimation/02_ekf_ukf/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/ekf_ukf/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/04_estimation/02_ekf_ukf/README.md)

![Nonlinear transformation](../../assets/figures/unscented_transform.svg)

## 1. Intuition

Vehicle motion contains $\cos\theta$, and range to a landmark contains a square root. Passing a Gaussian distribution through such functions bends it like a banana, so it is no longer Gaussian.

There are two compromises. **EKF** draws a tangent at the current estimate and computes as if that straight line were the true function. **UKF** picks a few points that represent the distribution, passes them through the true function, and then measures the mean and covariance of the resulting points.

The key question is this: **what separates when a tangent is good enough from when it falls short?**

![Animated example](results/animation.gif)

Both start from the same wrong position. The gray car is the true vehicle. EKF remains overconfident even when off by several meters, causing NEES to spike sharply.

## 2. Problem Formulation

- **Input**: velocity and steering angle commands, range and bearing to landmarks with known positions
- **Output**: estimate and covariance of vehicle pose $(x, y, \theta)$
- **Assumptions**: noise is Gaussian, and we know which landmark is being observed

| Symbol | Meaning |
| --- | --- |
| $f, h$ | Nonlinear motion model and measurement model |
| $F, H$ | Jacobian matrices of $f$ and $h$ evaluated at the estimate |
| $\mathcal{X}_i, W_i$ | $i$-th sigma point and weight |
| $n, \kappa$ | State dimension, scaling parameter controlling point spread |
| $r$ | Range to the landmark |
| $\sigma_p$ | Standard deviation of vehicle position |
| $\sigma_r, \sigma_b$ | Range noise (0.3 m), bearing noise ($2^\circ$) |

## 3. Derivation

**Step 1. Write the models.** Motion follows the bicycle model, and measurement consists of range and bearing to a landmark $(m_x, m_y)$.

$$
h(x) = \begin{bmatrix} \sqrt{(m_x - x)^2 + (m_y - y)^2} \\
\text{atan2}(m_y - y, m_x - x) - \theta \end{bmatrix} \qquad (1)
$$

**Step 2. EKF: replace with a tangent.** Letting $\Delta x = m_x - x$ and $\Delta y = m_y - y$,

$$
H = \begin{bmatrix} -\Delta x/r & -\Delta y/r & 0 \\
\Delta y/r^2 & -\Delta x/r^2 & -1 \end{bmatrix} \qquad (2)
$$

The mean is propagated using the true functions $f, h$, while $F$ and $H$ are used only for the covariance and gain. The rest is the same as the Kalman filter.

**Step 3. UKF: choose representative points.** These consist of the mean and $2n$ points spread out in both directions along the square root of the covariance.

$$
\mathcal{X}_0 = \hat{x}, \qquad \mathcal{X}_{\pm i} = \hat{x} \pm \left(\sqrt{(n + \kappa)P}\right)_i, \qquad W_0 = \frac{\kappa}{n + \kappa}, \qquad W_i = \frac{1}{2(n + \kappa)} \qquad (3)
$$

The weighted mean and covariance of these points are exactly $\hat{x}$ and $P$.

**Step 4. Transform and re-measure.** Pass all points through $h$, and compute the resulting mean $\bar{z}$, covariance $S$, and cross-covariance $C$ with the state.

$$
K = CS^{-1}, \qquad \hat{x}^+ = \hat{x} + K(z - \bar{z}), \qquad P^+ = P - KSK^T \qquad (4)
$$

No derivatives are needed.

## 4. Analysis and Predictions

**Error of a single transformation.** Given range $r$ and bearing standard deviation $\sigma$, the mean of $r\cos\theta$ can be computed exactly.

$$
E[r\cos\theta] = r e^{-\sigma^2/2} \approx r\left(1 - \frac{\sigma^2}{2} + \frac{\sigma^4}{8}\right) \qquad (5)
$$

EKF gives $r$ regardless of $\sigma$. In UKF, setting $n + \kappa = 3$ yields $r(2 + \cos(\sqrt{3}\sigma))/3$, whose expansion matches all three terms of Eq. (5).

**Boundary where the tangent breaks down.** When position is uncertain by $\sigma_p$, the second-order term discarded by the tangent is roughly $\sigma_p^2/2r$ in range and $(\sigma_p/r)^2$ in bearing. Once this exceeds the sensor noise, the filter believes it has information that is not actually there. Therefore, the safe regime is

$$
\sigma_p < \sqrt{2r\sigma_r}, \qquad \sigma_p < r\sqrt{\sigma_b} \qquad (6)
$$

Heading $\theta$ enters Eq. (1) linearly by simple addition, so it does not appear in this condition.

> **Predictions**
> 1. When bearing uncertainty is $30^\circ$, EKF's mean is off by 15%, whereas UKF is off by less than 0.1%.
> 2. Since the first landmark is 25 m away, EKF begins to become overconfident once initial position error exceeds about 3.9 m.
> 3. Even if position is known to 0.1 m, EKF becomes overconfident again when passing within 0.5 m of a landmark.

## 5. Implementation

Both filters are implemented in [filters.py](filters.py). The UKF update step is as follows.

```python
points, weights = sigma_points(x, P)                                # Eq. (3)
offsets = measure(points, landmark) - center
offsets[:, 1] = wrap_angle(offsets[:, 1])
mean = weights @ offsets
spread = offsets - mean
S = (weights * spread.T) @ spread + R
cross = (weights * (points - x).T) @ spread                         # C in Eq. (4)
```

Angles cannot be averaged directly: the average of $179^\circ$ and $-179^\circ$ would become $0^\circ$. Instead, differences from a reference measurement `center` are wrapped first before taking the mean.

## 6. Experiments

**Conditions**: driving at 3 m/s for 30 s, observing 3 landmarks one at a time in rotation every 0.1 s, initial heading standard deviation $30^\circ$, 100 trials. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Single Transformation

![Single transformation](results/transform.png)

| Bearing std [deg] | Exact mean [m] | EKF [m] | UKF [m] |
| ---: | ---: | ---: | ---: |
| 5 | 19.924 | 20.000 | 19.924 |
| 10 | 19.698 | 20.000 | 19.698 |
| 30 | 17.438 | 20.000 | 17.441 |
| 60 | 11.558 | 20.000 | 11.729 |

Prediction 1 holds.

### 6.2 Consistency During Driving

![NEES](results/nees.png)

A NEES of 3 indicates consistency, corresponding to a median of 2.37.

| Initial position std [m] | EKF: first 2 s median | EKF: mean | UKF: first 2 s median | UKF: mean |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 2.22 | 2.8 | 2.22 | 2.7 |
| 2 | 2.23 | 2.8 | 2.22 | 2.8 |
| 5 | 2.53 | 5.7 | 2.20 | 3.3 |
| 10 | 4.52 | 79.9 | 2.27 | 4.5 |
| 20 | 29.01 | 6900.8 | 2.55 | 64.5 |

Prediction 2 holds. EKF's mean begins to grow between 2 m and 5 m, matching the 3.9 m boundary from Eq. (6). UKF also breaks down at 20 m: the distribution is too curved to be represented by 7 points.

**Sudden spike at 24 s.** In the figure, EKF's NEES suddenly jumps to 78 at 24 s. In the noise-free trajectory, that is the moment the vehicle passes 0.29 m from the third landmark. Although position was known to 0.1 m, $\sigma_p/r$ grew large and broke the tangent approximation. Prediction 3 holds. UKF barely flinched at the same moment.

This phenomenon appears only in the mean and not in the median, because only a few runs out of 100 fail dramatically. Such failures are hard to catch with just a few test drives.

### 6.3 So Should We Always Use UKF?

Over the final 5 s, the median position error is identical at 0.098 m for both filters. Runtime is 0.11 ms for EKF and 0.18 ms for UKF. Within the regime satisfying Eq. (6), using UKF offers no gain.

**Takeaway**: Whether a tangent is enough depends not on the shape of the nonlinear function itself, but on **how large the uncertainty is relative to the curvature**.

## 7. Limitations

- **Both are unimodal**: If two locations are plausible, both output the middle between them. A [Particle Filter](../03_particle_filter/README.en.md) is needed.
- **Heading is treated like an ordinary scalar**: This approach does not carry over to 3D attitude. [ESKF](../04_eskf/README.en.md) addresses this.
- **Overconfidence does not heal on its own**: Once EKF shrinks its covariance too much, it ignores new measurements. In the 10 m experiment, it took 10 s to recover.

## 8. Check Your Understanding

1. If a landmark is 200 m away, how much initial position error can EKF tolerate?

<details><summary>Answer</summary>

From Eq. (6), the range condition gives $\sqrt{2 \times 200 \times 0.3} \approx 11$ m, and the bearing condition gives $200\sqrt{0.035} \approx 37$ m. The smaller value, 11 m, is the limit. The farther the landmark, the better the tangent holds.

</details>

2. Does replacing the range sensor with one 10 times more accurate make EKF safer?

<details><summary>Answer</summary>

No. As $\sigma_r$ shrinks, the limit in Eq. (6) also shrinks by a factor of $\sqrt{10}$. A more accurate sensor leaves less room for measurement noise to mask linearization error.

</details>

## References

**Papers**

1. G. L. Smith, S. F. Schmidt, L. A. McGee, [Application of Statistical Filter Theory to the Optimal Estimation of Position and Velocity on Board a Circumlunar Vehicle](https://ntrs.nasa.gov/citations/19620006857), NASA TR R-135, 1962<br>Early original source of the EKF from lunar navigation.
2. S. J. Julier, J. K. Uhlmann, [New Extension of the Kalman Filter to Nonlinear Systems](https://doi.org/10.1117/12.280797), SPIE Proceedings 3068, 1997<br>Early original source of the UKF using representative points instead of tangents.
3. S. J. Julier, J. K. Uhlmann, [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141), Proceedings of the IEEE, 2004<br>Explains tangent bias using polar-to-Cartesian conversion, connecting directly to Section 6.1.

**Further Reading**

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005
- Localization examples in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
