<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ESKF

> **Summary**: Integrate attitude directly using a rotation matrix, while the Kalman filter estimates only the small error alongside it.
>
> **Full Name**: ESKF = Error-State Kalman Filter
>
> **Abbreviations**: IMU (Inertial Measurement Unit) · GPS (Global Positioning System) · NEES (Normalized Estimation Error Squared) · RMSE (Root Mean Square Error) · LiDAR (Light Detection and Ranging) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kalman Filter](../01_kalman_filter/README.en.md), [EKF and UKF](../02_ekf_ukf/README.en.md) · **Run**: From the repository root, run `pip install -e .` then `python 04_estimation/04_eskf/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/eskf/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/04_estimation/04_eskf/README.md)

![ESKF flow](../../assets/figures/eskf_loop.svg)

## 1. Intuition

An IMU reports acceleration and angular velocity 100 times per second. It is smooth, but drifts as you integrate it. GPS arrives only once per second and jumps by about 1 m each time, yet it does not drift. Each sensor compensates for the other's weakness.

The difficulty is 3D attitude. A rotation matrix has 9 numbers but only 3 degrees of freedom, so if you add or average rotation matrices, the result is no longer a valid rotation. The Error-State Kalman Filter (ESKF) does not estimate attitude directly. Instead, it keeps the IMU-integrated attitude as a nominal reference and estimates only **how much the reference deviates from the truth**. Because the error is small, it can be treated as an ordinary 3-element vector.

GPS provides only position. The key question is this: **when measuring position alone, how can the filter infer heading and sensor biases, and when is it unable to do so?**

![Animated example](results/animation.gif)

GPS drops out at 60 s. As the error grows, the uncertainty believed by the filter (circle and dashed line) grows along with it.

## 2. Problem Formulation

- **Inputs**: IMU acceleration and angular velocity (100 Hz), GPS position (1 Hz)
- **Outputs**: position, velocity, attitude, biases of both sensors, and a 15-dimensional error covariance
- **Assumptions**: the direction and magnitude of gravity are known, and the GPS antenna is co-located with the IMU

| Symbol | Meaning |
| --- | --- |
| $p, v, R$ | Nominal position, velocity, attitude (vehicle $\to$ world) |
| $b_a, b_g$ | Accelerometer and gyroscope biases |
| $\delta x$ | Error state $(\delta p, \delta v, \delta\theta, \delta b_a, \delta b_g)$ |
| $a_m, \omega_m$ | Acceleration and angular velocity measured by the IMU |
| $[a]_\times$ | Skew-symmetric matrix such that $[a]_\times b = a \times b$ |
| $\mathbf{g}, g$ | Downward gravity vector and its magnitude (9.81 m/s²) |
| $T$ | IMU sampling interval (0.01 s) |

## 3. Derivation

**Step 1. Integrate the nominal state.** Since the accelerometer also measures the reaction force supporting against gravity, rotate the measurement into the world frame and add gravity.

$$
\dot{p} = v, \qquad \dot{v} = R(a_m - b_a) + \mathbf{g}, \qquad \dot{R} = R[\omega_m - b_g]_\times \qquad (1)
$$

**Step 2. Define the error.** Only the attitude error is multiplicative rather than additive.

$$
R_{true} = R \exp([\delta\theta]_\times) \approx R(I + [\delta\theta]_\times) \qquad (2)
$$

**Step 3. Derive the error kinematics.** Substitute Eq. (2) into Eq. (1) and apply the cross-product anticommutativity $\delta\theta \times a = -a \times \delta\theta$, discarding second-order error products. Writing $a = a_m - b_a$ and $\omega = \omega_m - b_g$ gives

$$
\dot{\delta p} = \delta v, \qquad \dot{\delta v} = -R[a]_\times \delta\theta - R \delta b_a, \qquad \dot{\delta\theta} = -[\omega]_\times \delta\theta - \delta b_g \qquad (3)
$$

Because this system is linear in the error state, the covariance is propagated using the standard Kalman filter prediction equation.

**Step 4. Correct with GPS and inject.** The measurement observes only the position error. The estimated $\delta x$ is injected into the nominal state, and the error state is reset to zero. Attitude is updated multiplicatively while the remaining states are updated additively.

$$
\delta x = K(z - p), \qquad R \leftarrow R \exp([\delta\theta]_\times) \qquad (4)
$$

Because the nominal reference frame has shifted, the attitude error covariance is also transformed by $I - [\delta\theta]_\times/2$.

## 4. Analysis and Predictions

**How far does it drift with IMU alone?** Integrate Eq. (3). A tilt error $\alpha$ causes part of gravity to be mistaken for horizontal acceleration, and a gyroscope bias causes that tilt error to grow continuously.

$$
e_{tilt} = \frac{g\alpha t^2}{2}, \qquad e_{accel} = \frac{b_a t^2}{2}, \qquad e_{gyro} = \frac{g b_g t^3}{6} \qquad (5)
$$

**What is observable?** The specific force measured by the accelerometer splits into horizontal acceleration and the vertical component opposing gravity. A heading error $\delta\psi$ around the vertical axis rotates only the horizontal component in the wrong direction. The resulting rate of change of velocity error is

$$
|\dot{\delta v}| = a_h |\delta\psi| \qquad (6)
$$

where $a_h$ is the horizontal acceleration. During constant-speed straight driving, $a_h = 0$, so a heading error leaves no trace in position.

Tilt always leaves a trace because of gravity, but accelerometer bias leaves the exact same trace. Driving straight only reveals their sum, so the tilt error remains near $0.05/9.81$ rad, or $0.29^\circ$, corresponding to the initial uncertainty of the accelerometer bias.

> **Predictions**
> 1. Without GPS for 60 s, a gyroscope bias of 0.01 deg/s alone causes 62 m of drift.
> 2. During constant-speed straight driving, heading error does not shrink and instead grows due to gyroscope bias, while tilt error stalls near $0.29^\circ$. Driving an S-curve reduces both.
> 3. Even when the filter does not know the heading, it accurately reports that it does not know. The average NEES is 15.

## 5. Implementation

This is the discretization of Eq. (3) in [eskf.py](eskf.py).

```python
F = np.eye(15)
F[P, V] = dt * np.eye(3)
F[V, TH] = -self.R @ skew(a) * dt
F[V, BA] = -self.R * dt
F[TH, TH] = turn.T
F[TH, BG] = -dt * np.eye(3)
```

`P`, `V`, `TH`, `BA`, and `BG` are `slice` objects indexing blocks of three entries in the 15-dimensional vector. Each line of code corresponds one-to-one with a block in the equation.

Because sign mistakes are easy to make, the experiments were designed to be verifiable. The IMU measurements were generated so that discrete integration reproduces the ground-truth trajectory exactly. Thus, when noise is turned off, all remaining error comes solely from intentionally injected perturbations and can be compared directly against Eq. (5).

## 6. Experiments

**Setup**: 10 m/s, GPS noise 1 m. Initial standard deviations are 1 m for position, 0.5 m/s for velocity, $3^\circ$ for attitude, 0.05 m/s² for accelerometer bias, and 0.1 deg/s for gyroscope bias. Section 6.1 runs once without noise, and the rest are averaged over 60 runs. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Running on IMU Alone

![Drift](results/drift.png)

Errors were enabled one at a time. Cell values are predicted / measured.

| Error Source | 10 s [m] | 30 s [m] | 60 s [m] |
| --- | ---: | ---: | ---: |
| Tilt 0.1 deg | 0.86 / 0.86 | 7.70 / 7.70 | 30.82 / 30.82 |
| Accel bias 0.01 m/s² | 0.50 / 0.50 | 4.50 / 4.50 | 18.00 / 18.00 |
| Gyro bias 0.01 deg/s | 0.29 / 0.28 | 7.70 / 7.70 | 61.64 / 61.62 |

Prediction 1 holds. At these magnitudes, tilt dominates up to 30 s, after which gyroscope bias becomes the largest source of error.

### 6.2 Straight Driving Cannot Observe Heading

![Observability](results/observability.png)

Results are over the final 10 s of a 60 s run.

| Trajectory | Position RMSE (per axis) [m] | Heading RMSE [deg] | Filter Uncertainty [deg] | Tilt RMSE [deg] | NEES (after 10 s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Constant-speed straight | 0.50 | 6.11 | 6.07 | 0.283 | 16.3 |
| S-curve | 0.52 | 1.18 | 1.18 | 0.173 | 16.3 |

Prediction 2 holds. On the straight trajectory, the heading error started near $3^\circ$ and grew past $6^\circ$, while the tilt error stayed at $0.283^\circ$. Yet **the position error is nearly identical across both trajectories.** Judging filter health by position alone misses a $6^\circ$ heading error.

Prediction 3 is only half right. The filter accurately reports how uncertain its heading is, yet the NEES is 16.3 rather than 15. In a separate test of 80 runs along a 40 s S-curve, NEES was $16.4 \pm 0.6$, making chance an unlikely explanation. We suspect slight overconfidence from discarding the second-order terms in Eqs. (2) and (3), though we did not isolate and verify this separately.

### 6.3 When GPS Drops Out

GPS was turned off after driving an S-curve for 60 s.

| Outage Duration [s] | Horizontal Position RMSE [m] | Filter Uncertainty [m] |
| ---: | ---: | ---: |
| 0 | 0.70 | 0.79 |
| 5 | 1.62 | 1.73 |
| 10 | 3.18 | 3.21 |
| 30 | 18.02 | 17.53 |
| 60 | 83.91 | 82.87 |

Even after 60 s, the filter predicted the magnitude of its own error within roughly 1%. Under these conditions, the error approaches half of a 3.5 m lane width in just 5 s. Getting through a tunnel requires additional sensors such as wheel odometry or LiDAR.

**Takeaway**: What an ESKF can observe depends not only on the sensors, but also on **how the vehicle moves**.

## 7. Limitations

- **Requires a reasonably accurate initial attitude**: The formulation relies on the small-error assumption. When the initial heading is completely unknown, a global search method such as a [Particle Filter](../03_particle_filter/README.en.md) is needed first.
- **Does not reject outliers**: Multipath GPS measurements reflected off buildings will pull the estimate away. In practice, measurements are discarded when the innovation is too large relative to its covariance.
- **Idealized experiments**: Sensor time delays, lever-arm offset between the antenna and the IMU, and chassis vibrations are absent.

## 8. Check Your Understanding

1. On a straight road, how can the vehicle observe its heading without changing lanes?

<details><summary>Answer</summary>

Accelerate or brake. In Eq. (6), $a_h$ only needs to be horizontal acceleration, so longitudinal acceleration works just as well. Turning is not the only maneuver that provides heading information.

</details>

2. If the gyroscope is replaced with one having 10 times lower bias, does the time it can survive without GPS increase by 10 times? Assume only gyroscope bias is present.

<details><summary>Answer</summary>

No. In Eq. (5), the error grows proportionally to $t^3$, so the time to reach the same error increases by $10^{1/3} \approx 2.2$ times.

</details>

## References

**Papers**

1. S. I. Roumeliotis, G. S. Sukhatme, G. A. Bekey, [Circumventing Dynamic Modeling: Evaluation of the Error-State Kalman Filter Applied to Mobile Robot Localization](https://doi.org/10.1109/ROBOT.1999.772597), ICRA, 1999<br>Why dead-reckoning with inertial sensors and estimating only the error works; a foundational robotics paper.
2. S. Hong, M. H. Lee, H.-H. Chun, S.-H. Kwon, J. L. Speyer, [Observability of Error States in GPS/INS Integration](https://doi.org/10.1109/TVT.2004.841540), IEEE Transactions on Vehicular Technology, 2005<br>Which error states become observable depending on vehicle motion; directly connects to Section 6.2.
3. J. Solà, [Quaternion Kinematics for the Error-State Kalman Filter](https://arxiv.org/abs/1711.02508), arXiv, 2017<br>Tutorial deriving all equations from scratch.

**Further Reading**

- C++ code from the ESKF and LiDAR SLAM book in [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)
