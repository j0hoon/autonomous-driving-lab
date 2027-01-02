<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PID

> **One-line summary**: Steer by multiplying lateral error, its integral, and its rate of change by respective gains.
>
> **Name**: PID = Proportional-Integral-Derivative
>
> **Abbreviations**: LQR (Linear Quadratic Regulator) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 02_control/01_pid/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/pid/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/01_pid/README.md)

![PID lateral control](../../assets/figures/pid_lateral.svg)

## 1. Intuition

If a car drifts to the left of the lane, turn the steering wheel to the right. PID splits this action into three parts:

- **P (Present)**: The farther off-path, the more you steer.
- **D (Future)**: If you are already turning back toward the path, ease off the steering early.
- **I (Past)**: If an error persists, gradually steer a little more.

This topic centers on one key question: **Why isn't P alone enough?**

![Animated example](results/animation.gif)

Above, without the derivative term, oscillations grow until the vehicle leaves the path. Increasing the derivative gain quickly damps them out.

## 2. Problem Formulation

- **Inputs**: Lateral error $e$, heading error $\theta_e$
- **Output**: Steering angle $\delta$
- **Assumption**: No tire slip ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md))

| Symbol | Meaning |
| --- | --- |
| $e, \theta_e$ | Lateral error, heading error |
| $k_p, k_i, k_d$ | Proportional, integral, derivative gains |
| $L, v$ | Wheelbase, speed |
| $\tau$ | Steering actuator time constant |
| $R$ | Road radius of curvature |

## 3. Derivation

**Step 1. Sum the three terms.** Drifting to the left ($e > 0$) requires steering to the right ($\delta < 0$), so we apply a negative sign.

$$
\delta = -\left(k_p e + k_i \int e dt + k_d \dot{e}\right) \qquad (1)
$$

**Step 2. Avoid direct numerical differentiation.** Differentiating noisy measurements amplifies noise. Instead, the rate of change of lateral error follows directly from geometry.

$$
\dot{e} = v \sin\theta_e \qquad (2)
$$

## 4. Analysis and Predictions

On a straight road with small errors, $\ddot{e} = v\dot{\theta}_e = (v^2/L)\delta$. Setting $k_i = 0$ and substituting Eq. (1) gives

$$
\ddot{e} + \frac{v^2}{L}k_d \dot{e} + \frac{v^2}{L}k_p e = 0 \qquad (3)
$$

When $k_d = 0$, the damping term vanishes. The vehicle oscillates forever like a mass on a spring. **This is why P alone cannot track a path.**

Including the steering lag $\tau$ turns the characteristic equation into a third-order polynomial:

$$
\tau s^3 + s^2 + \frac{v^2}{L}k_d s + \frac{v^2}{L}k_p = 0
$$

Applying the Routh stability criterion yields the stability condition:

$$
k_d > \tau k_p \qquad (4)
$$

A different issue arises on curved roads. To follow a circle of radius $R$, the vehicle must maintain a steering angle of $\arctan(L/R)$. When $k_i = 0$, this steering angle can only come from a non-zero error, leaving a steady-state error:

$$
e_{ss} = -\frac{\arctan(L/R)}{k_p} \qquad (5)
$$

> **Predictions**
> 1. When $k_d = 0$, the system is unstable regardless of $k_p$.
> 2. The minimum required $k_d$ is proportional to $k_p$, and is larger than Eq. (4) due to the control period.
> 3. On curves, the vehicle drifts outward by Eq. (5), and adding the I term eliminates this offset.

The boundary including the control period is computed numerically as the point where the eigenvalue magnitude of the discrete-time model equals 1.

## 5. Implementation

The core logic is four lines in [pid.py](pid.py).

```python
lateral_error, heading_error = path.errors(state)
self.integral += lateral_error * CONTROL_DT
error_rate = state.v * np.sin(heading_error)                                                   # Eq. (2)
return 0.0, -(self.kp * lateral_error + self.ki * self.integral + self.kd * error_rate)        # Eq. (1)
```

## 6. Experiments

**Conditions**: Wheelbase 2.7 m, $\tau$ = 0.2 s, control period 0.05 s, v = 10 m/s. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Stability Boundary

![Stability boundary](results/stability.png)

On the left, the vehicle starts 0.5 m off-path. At $k_d$ = 0, oscillations keep growing.

| $k_p$ | Predicted: steering lag only | Predicted: with control period | Measured |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.020 | 0.023 | 0.025 |
| 0.2 | 0.040 | 0.047 | 0.049 |
| 0.4 | 0.080 | 0.098 | 0.100 |
| 0.6 | 0.120 | 0.155 | 0.156 |

Both Predictions 1 and 2 hold. The measured boundary is always greater than 0, and stays within 0.003 of the prediction that includes the control period.

### 6.2 Steady-State Error on Curves

![Steady-state error](results/steady_error.png)

Results on a circle of radius 50 m. Negative values indicate drifting toward the outside of the curve.

| $k_p$ | $k_i$ | Predicted [m] | Measured [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0 | -0.539 | -0.534 |
| 0.2 | 0 | -0.270 | -0.268 |
| 0.4 | 0 | -0.135 | -0.134 |
| 0.2 | 0.05 | 0 | -0.008 |

Prediction 3 holds within about 1%. The remaining 0.008 m when the I term is enabled is simply still converging.

**Summary**: The D term is mandatory rather than optional, and $k_d$ must be chosen well above the $0.25k_p$ boundary.

## 7. Limitations

- **Unaware of road curvature**: It reacts only after an error develops. Feedforward control that anticipates curvature is covered in [LQR](../04_lqr/README.en.md).
- **Non-intuitive gain tuning**: [Pure Pursuit](../02_pure_pursuit/README.en.md) uses path geometry and has only a single parameter.
- **Fragile under large errors**: Large gains hit steering limits and cause tracking failure. See the [Controller Comparison](../06_comparison/README.en.md).

## 8. Check Your Understanding

1. When $k_p$ = 0.5 and $\tau$ = 0.3 s, what is the minimum $k_d$ required if the control period is ignored?

<details><summary>Answer</summary>

From Eq. (4), $k_d > 0.3 \times 0.5 = 0.15$. With control period delay, an even larger value is needed.

</details>

2. Speed does not appear in Eq. (4). Does that mean the same gains can be used regardless of speed?

<details><summary>Answer</summary>

That is true only for stability when $\tau$ is the sole delay. However, because the coefficients in Eq. (3) are proportional to $v^2$, response speed and damping change with velocity. Moreover, higher speeds produce faster responses and amplify the effect of the control period delay, so gains are scheduled with speed in practice.

</details>

## References

**Papers**

1. N. Minorsky, [Directional Stability of Automatically Steered Bodies](https://doi.org/10.1111/j.1559-3584.1922.tb04958.x), Journal of the American Society for Naval Engineers, 1922<br>The original paper on PID control, arising from automatic ship steering.
2. R. Marino, S. Scalzi, M. Netto, [Nested PID Steering Control for Lane Keeping in Autonomous Vehicles](https://doi.org/10.1016/j.conengprac.2011.08.005), Control Engineering Practice, 2011<br>An example of nested PID control for lane keeping.
3. K. H. Ang, G. Chong, Y. Li, [PID Control System Analysis, Design, and Technology](https://doi.org/10.1109/TCST.2005.847331), IEEE Transactions on Control Systems Technology, 2005 ([open-access copy](https://eprints.gla.ac.uk/3817/))<br>A comprehensive summary of each term's role, tuning, and integral windup.

**Further Reading**

- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press
- Control chapter in [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving)
