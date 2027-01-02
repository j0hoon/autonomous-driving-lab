<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Stanley

> **TL;DR**: Align the front wheels with the path, and steer further toward the path in proportion to how far off the path the front wheels are.
>
> **Name**: Stanley = the Stanford University autonomous vehicle that won the 2005 DARPA Grand Challenge desert race
>
> **Abbreviation**: DARPA (Defense Advanced Research Projects Agency) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Pure Pursuit](../02_pure_pursuit/README.en.md) · **Run**: from the repo root, `pip install -e .` then `python 02_control/03_stanley/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/stanley/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/03_stanley/README.md)

![Stanley geometry](../../assets/figures/stanley_geometry.svg)

## 1. Intuition

Pure Pursuit looks at a point ahead, whereas Stanley looks at **the path directly beneath the front wheels**. It does two things:

- Steer the front wheels in the same direction as the path.
- If the front wheels have drifted off the path, steer further toward the path—turning less aggressively when moving fast.

This is the method used by Stanley, the winning vehicle of the 2005 DARPA Grand Challenge.

There is one central question here: **Why divide by speed?**

![Animation example](results/animation.gif)

Even when the speed differs by a factor of 3, the time it takes for the error to decay is nearly the same.

## 2. Problem Formulation

- **Inputs**: front-axle lateral error $e_f$, heading error $\theta_e$, speed $v$
- **Output**: steering angle $\delta$
- **Assumption**: no tire slip ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md))

| Symbol | Meaning |
| --- | --- |
| $e_f$ | Lateral error at the front-axle center |
| $e$ | Lateral error at the rear-axle center |
| $\theta_e$ | Heading error (vehicle minus path) |
| $k$ | Gain [1/s] |
| $L, v$ | Wheelbase, speed |
| $\tau$ | Steering actuator time constant |

## 3. Derivation

**Step 1. Find the direction the front wheels move.** The travel direction of the front wheels is tilted by $\theta_e + \delta$ relative to the path. For small steering angles, the front-wheel speed equals $v$, so

$$
\dot{e}_f = v \sin(\theta_e + \delta) \qquad (1)
$$

**Step 2. Make the error decay exponentially.** To obtain $\dot{e}_f = -k e_f$, small angles require $\theta_e + \delta = -k e_f / v$. Applying $\arctan$ ensures the correction never exceeds 90 degrees even when the error is large:

$$
\delta = -\theta_e - \arctan\left(\frac{k e_f}{v}\right) \qquad (2)
$$

This is why we divide by speed: the faster the vehicle moves, the faster it approaches the path at a given angle, so dividing by $v$ keeps the convergence rate constant.

## 4. Analysis and Predictions

Substituting Eq. (2) into Eq. (1) gives

$$
\dot{e}_f = -\frac{k e_f}{\sqrt{1 + (k e_f / v)^2}} \approx -k e_f \qquad (3)
$$

When the error is small, $e_f$ decays with time constant $1/k$, regardless of speed.

Linearizing the system with steering lag $\tau$ yields the characteristic equation:

$$
\tau s^3 + s^2 + \left(\frac{v}{L} + k\right)s + \frac{kv}{L} = 0
$$

Applying the Routh criterion shows that the system is always stable for $v \le L/\tau$, while at higher speeds an upper bound on the gain appears:

$$
k < \frac{v}{\tau v - L} \qquad (4)
$$

On a curve, even if the front wheels stay on the path, the rear wheels cut inward. When the front wheels trace a circle of radius $R$, the rear wheels trace a circle of radius $\sqrt{R^2 - L^2}$:

$$
e = R - \sqrt{R^2 - L^2} \approx \frac{L^2}{2R} \qquad (5)
$$

> **Predictions**
> 1. Convergence time is $1/k$, independent of speed.
> 2. The higher the speed, the smaller the maximum usable gain.
> 3. On a curve, the rear wheels cut inward by the amount given in Eq. (5).

## 5. Implementation

The core logic lies in two parts of [stanley.py](stanley.py): shifting the state from the rear axle to the front axle, then applying Eq. (2).

```python
front = replace(state, x=state.x + self.wheelbase * np.cos(state.yaw),
                y=state.y + self.wheelbase * np.sin(state.yaw))
front_error, heading_error = path.errors(front)
return 0.0, float(-heading_error - np.arctan2(self.gain * front_error, state.v))   # Eq. (2)
```

Using `arctan2` avoids division by zero even when stationary ($v = 0$).

## 6. Experiments

**Conditions**: wheelbase 2.7 m, $\tau$ = 0.2 s, control period 0.05 s. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Convergence Time and Stability Boundary

![Convergence and stability boundary](results/stability.png)

On the left are the results starting from a 0.5 m offset with $k$ = 0.5 /s, measuring the time for the error to drop to $1/e$ of its initial value.

| v [m/s] | Predicted time constant [s] | Measured [s] |
| ---: | ---: | ---: |
| 5 | 2.00 | 1.90 |
| 10 | 2.00 | 2.00 |
| 15 | 2.00 | 1.95 |

Prediction 1 holds: the curves for all three speeds nearly overlap.

| v [m/s] | Predicted: steering lag only [1/s] | Predicted: with control period [1/s] | Measured [1/s] |
| ---: | ---: | ---: | ---: |
| 5 | Always stable | 24.41 | 23.95 |
| 10 | Always stable | 12.09 | 12.61 |
| 15 | 50.0 | 7.25 | 7.48 |
| 20 | 15.4 | 5.45 | 5.61 |
| 25 | 10.9 | 4.54 | 4.66 |

Prediction 2 also holds. However, Eq. (4)—which considers steering lag alone—greatly overestimates the real limit. Eq. (4) predicts the controller is always stable at 10 m/s, yet in practice it becomes unstable at $k$ = 12.6. **Omitting the control period leads to the wrong conclusion.**

### 6.2 Rear-Axle Error on Curves

![Curve tracking](results/curve.png)

| R [m] | Predicted [m] | Measured [m] |
| ---: | ---: | ---: |
| 25 | 0.146 | 0.144 |
| 50 | 0.073 | 0.069 |
| 100 | 0.036 | 0.033 |

Prediction 3 matches within 4 mm. Changing the gain does not eliminate this offset, because it is an inherent consequence of using the front axle as the reference point.

**Summary**: A gain of $k$ = 1–2 /s, well below the stability limit, is a good starting point.

## 7. Limitations

- **Off-tracking at the rear axle**: The sharper the curve, the larger the inward offset in Eq. (5).
- **No lookahead**: Because it only uses the path's current heading, changes in curvature are met with a response delayed by the steering lag.
- **Sensitive to path heading**: Because $\theta_e$ is added directly to the steering angle, a noisy or jagged path causes steering oscillation.
- **Inaccurate at high speed**: It does not account for tire slip.

## 8. Check Your Understanding

1. A vehicle with a 3 m wheelbase drives around a circle of radius 20 m. How far inward do the rear wheels cut?

<details><summary>Answer</summary>

From Eq. (5), $L^2/(2R) = 9/40 = 0.225$ m. The exact value is 0.226 m.

</details>

2. When the lateral error is very large ($k e_f \gg v$), how does the vehicle move?

<details><summary>Answer</summary>

The $\arctan$ term approaches 90 degrees, and Eq. (3) becomes $\dot{e}_f \approx -v$. The front wheels approach the path perpendicularly, and the error decreases at a constant speed rather than exponentially. In practice, steering-angle limits make it slower than that.

</details>

## References

**Papers**

1. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun, [Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing](https://doi.org/10.1109/ACC.2007.4282788), American Control Conference, 2007 ([Free PDF](https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf))<br>Derivation and convergence analysis of the control law.
2. S. Thrun et al., [Stanley: The Robot that Won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), Journal of Field Robotics, 2006 ([Free PDF](https://ai.stanford.edu/~gabeh/papers/thrun.stanley05.pdf))<br>How the controller was integrated into the full vehicle system.
3. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>Side-by-side comparison with other controllers across gains, speeds, and path geometries.

**Further Reading**

- Stanley example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
