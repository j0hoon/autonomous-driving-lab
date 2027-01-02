<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kalman Filter: CARLA Experiments

> **One-line summary**: Even on CARLA vehicles, the Kalman gain remains exactly the precomputed value. Yet even when the exact acceleration magnitude is measured and given to the filter, position error is 1.12 m instead of 0.52 m, and NEES is 10.6 instead of 2. This happens because real acceleration persists for about 1.7 s once it starts. Accounting for this correlation time and scaling the process noise by 5.8× brings NEES down to 1.13.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · EKF (Extended Kalman Filter) · UKF (Unscented Kalman Filter) · GNSS (Global Navigation Satellite System) · NEES (Normalized Estimation Error Squared) · NIS (Normalized Innovation Squared) · RMSE (Root Mean Square Error)
>
> **Original document**: [Kalman Filter](../../../04_estimation/01_kalman_filter/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/04_estimation/01_kalman_filter/run.py --port 2000`. Use `--replot` without a server (~1 min)

![CARLA view](results/carla.gif)

A behind-the-car view of a vehicle obeying traffic lights along an arterial road in Town05. On the right is its position error. Even knowing the exact acceleration magnitude, the red filter strays outside its own confidence band, while the green filter stays mostly inside. Recorded with [film_traffic.py](film_traffic.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| Gain is determined without looking at data | Position gain 0.1090, matches prediction | None; measurements do not enter the gain equation |
| Given the exact noise, the filter's uncertainty is calibrated | NEES 1.99 (nominal 2) | Acceleration is not drawn freshly at every step; starts and stops persist for several seconds |
| Underestimating noise is much more dangerous | 0.3× gives NEES 12.28; 3× gives 1.12 | The optimal multiplier may not be 1 |

## 2. Test Conditions

- **Location**: Three straight east-west arterial roads in Town05 with signalized intersections
- **Vehicles**: 24 Tesla Model 3 cars driven by [IDM](../../../06_prediction/02_idm_mobil/README.en.md) (Intelligent Driver Model). Desired speeds vary per vehicle from 10.5 to 14 m/s; cars stop for lead vehicles and traffic lights, with acceleration capped at 3.5 m/s²
- **Traffic signals**: 16 s green, 3 s yellow, 13 s red
- **Sensors**: CARLA GNSS receiver on every car. Noise standard deviation 1.5 m, every 0.1 s—identical to the original experiment
- **Recordings**: Four 65 s runs. Acceleration statistics are measured from the first run (19 cars), and testing is performed only on the remaining three runs (62 cars). Segments after leaving the straight road are discarded, and trajectories that become too short are excluded. As in the original, the first 20 s are excluded from statistics
- **Filter**: Calls the [original code](../../../04_estimation/01_kalman_filter/kalman.py) directly. The state is longitudinal position and speed along the road
- **Difference from the original**: The original vehicle drew fresh white-noise acceleration every 0.1 s. Here we use the actual acceleration of cars driving like human drivers

## 3. Predictions

From the first recording, the acceleration standard deviation is $\sigma = 1.19$ m/s² and its correlation time is $\tau = 1.67$ s. The correlation time is the area under the autocorrelation curve.

**Gain.** Plugging 1.19 m/s² into original Eq. (6) gives a position gain of 0.1185 and a velocity gain of 0.0748.

**True error of a filter facing persistent acceleration.** Model acceleration as decaying with $e^{-t/\tau}$ and augment it beside the error $e$. Keeping the filter gain $K$ unchanged, we compute how the actual error propagates:

$$
\begin{aligned}
\Sigma^- &= A \Sigma A^T + W, \qquad A = \begin{bmatrix} F & g \\
0 & e^{-T/\tau} \end{bmatrix}, \qquad g = \begin{bmatrix} T^2/2 \\
T \end{bmatrix} \\
\Sigma &= L \Sigma^- L^T + N R N^T, \qquad L = \begin{bmatrix} I - KH & 0 \\
0 & 1 \end{bmatrix}, \qquad N = \begin{bmatrix} K \\
0 \end{bmatrix}
\end{aligned} \qquad (1)
$$

Here $\Sigma$ is the joint covariance of estimation error and acceleration, and $W$ contains only the innovation variance of acceleration $\sigma^2(1 - e^{-2T/\tau})$. Iterating until steady state and substituting the top-left two-state block as $P_{real}$ into original Eq. (7) yields the NEES.

**What noise value should be given to the filter?** Integrating acceleration over long times causes velocity variance to grow linearly with time. White acceleration drawn every step grows it by $\sigma_w^2 T$ per second, while persistent acceleration grows it by $2\sigma^2\tau$ per second. Equating the two gives

$$
\sigma_w = \sigma \sqrt{\frac{2\tau}{T}} = 1.19 \times 5.8 = 6.9 \text{ m/s}^2 \qquad (2)
$$

> **Predictions**
> 1. The gains match the original formula exactly: 0.1185 and 0.0748.
> 2. Even with the exact acceleration magnitude, RMSE is 1.192 m instead of 0.516 m, and NEES is 13.59 instead of 2.
> 3. This overconfidence shows up only weakly in NIS: 1.58 instead of 1.
> 4. Providing the value from Eq. (2) gives RMSE 0.709 m and NEES 1.21.

Eq. (1) was derived before recording in CARLA; only the two numbers $\sigma$ and $\tau$ were measured from the first recording.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Is the Gain Really Fixed?

| Metric | Original experiment (1 m/s²) | Prediction | CARLA |
| --- | ---: | ---: | ---: |
| Position gain | 0.1090 | 0.1185 | 0.1185 |
| Velocity gain [1/s] | 0.0629 | 0.0748 | 0.0748 |
| Position RMSE [m] | 0.496 | 1.192 | 1.115 (SE 0.030) |
| Within $2\sigma$ fraction | 0.953 | - | 0.620 |
| NEES (nominal 2) | 1.99 | 13.59 | 10.60 (0.64) |
| NIS (nominal 1) | - | 1.58 | 1.54 (0.03) |

**Predictions 1, 2, and 3 hold.** The gains agree to four decimal places. A fixed gain also means the gain does not look at the data—so **even when the model is wrong, the gain gives no warning.** The filter believes its error is 0.5 m when it is actually more than twice as large.

CARLA's NEES of 10.60 is 22% lower than predicted. Real acceleration is zero while stopped and large when pulling away, unlike Eq. (1) which assumes stationary fluctuations. Whether this accounts for the entire difference was not verified.

### 4.2 When Process Noise Is Misspecified

![Consistency](results/consistency.png)

The horizontal axis is the specified standard deviation divided by the measured 1.19 m/s².

| Multiplier | Original: RMSE [m] | Prediction [m] | CARLA [m] | Original: NEES | Prediction | CARLA | CARLA NIS |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.1 | 1.495 | 7.969 | 7.522 | 106.6 | 2341 | 2335 | 27.3 |
| 0.3 | 0.705 | 3.222 | 3.231 | 12.28 | 206.0 | 197.8 | 6.00 |
| **1** | **0.496** | 1.192 | **1.115** | **1.99** | 13.59 | **10.60** | 1.54 |
| 3 | 0.569 | 0.703 | 0.667 | 1.12 | 1.91 | 1.58 | 1.04 |
| 6 | - | 0.713 | 0.701 | - | 1.20 | 1.12 | 0.97 |
| 10 | 0.738 | 0.776 | 0.772 | 1.05 | 1.09 | 1.07 | 0.93 |
| 30 | 0.930 | 0.963 | 0.967 | 1.08 | 1.09 | 1.09 | 0.86 |

The conclusion that underestimating noise is far more dangerous still holds, and the severity is much worse. At 0.3×, position error reaches 3.2 m—**worse than the 1.5 m of raw GNSS without any filter.** The minimum-error multiplier is near 3, not 1.

NIS does signal overconfidence, but when NEES is 5× normal, NIS is only 1.5×. Because NIS is the only consistency metric observable on a real car, a value of 1.5 should not be dismissed lightly.

## 5. Why It Changed

We checked whether **persistent acceleration is the cause** in two ways. Eq. (2) keeps the filter untouched and only changes the noise parameter. The other adds acceleration as a third state that decays over 1.67 s—writing persistence directly into the model.

![Single drive](results/drive.png)

| Filter | Predicted RMSE [m] | CARLA RMSE [m] | Predicted NEES | CARLA NEES | CARLA NIS | Within $2\sigma$ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Measured std dev as-is | 1.192 | 1.115 (0.030) | 13.59 | 10.60 (0.64) | 1.541 | 0.620 |
| 6.9 m/s² from Eq. (2) | 0.709 | 0.696 (0.007) | 1.21 | 1.13 (0.02) | 0.968 | 0.972 |
| Acceleration augmented in state | 0.678 | 0.646 (0.008) | 2.00 | 1.54 (0.05) | 1.006 | 0.965 |

Keeping the acceleration magnitude identical and providing only the correlation time eliminates overconfidence. **Prediction 4 holds**, confirming that persistent acceleration is the cause. Augmenting acceleration into the state is 7% more accurate.

When the filter fails also matches this explanation. Splitting NEES by what the vehicle was doing gives:

| Filter | Stopped | Starting & accelerating | Constant speed | Decelerating |
| --- | ---: | ---: | ---: | ---: |
| Measured std dev as-is | 1.67 | 13.49 | 2.60 | **20.83** |
| 6.9 m/s² from Eq. (2) | 0.98 | 1.14 | 1.14 | 1.27 |
| Acceleration augmented in state | 1.16 | 1.58 | 1.37 | 2.00 |

Averages hide an important fact: the original filter fails most severely **while braking to a stop**—precisely when accurate position is needed most.

**Takeaway**: The process noise supplied to the filter should not be the acceleration magnitude alone, but **the combination of magnitude and correlation time**.

## 6. Limitations

- **Single driver type**: All 24 cars follow the same formula. Mixing in aggressive drivers changes $\sigma$ and $\tau$.
- **Overly clean GNSS**: CARLA draws independent measurement noise at every step. Real receivers have errors correlated over several seconds, creating the same issue on the measurement side.
- **Straight roads only**: Turning vehicles are covered in [EKF and UKF](../02_ekf_ukf/README.en.md).
- **Fixed signal timing**: All traffic lights run on a fixed clock; the number of starts and stops depends on this schedule.
