<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Pure Pursuit

> **Summary**: Pick a point ahead on the path and steer along a circular arc passing through it.
>
> **Name Origin**: Pure Pursuit — literally "purely pursuing" a target point ahead on the path.
>
> **Abbreviations**: RMS (Root Mean Square) · MPC (Model Predictive Control) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md) · **Run**: `pip install -e .` from the repo root, then `python 02_control/02_pure_pursuit/run.py`
>
> **Try It Yourself**: [Interactive Browser Viewer](https://j0hoon.github.io/autonomous-driving-lab/pure_pursuit/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/02_pure_pursuit/README.md)

![Pure Pursuit Geometry](../../assets/figures/pure_pursuit_geometry.svg)

## 1. Intuition

When driving, we don't stare right in front of the front wheels—we look further ahead and turn the steering wheel accordingly. Pure Pursuit works the same way. It picks a target point on the path at a distance $l_d$ ahead and traces a smooth circular arc from the vehicle's current position to that point.

- Looking too close pulls the vehicle back onto the path quickly, but the steering oscillates.
- Looking too far ahead gives a smooth ride, but cuts corners.

![Driving behavior by lookahead distance](results/animation.gif)

Real-time recording of driving the same S-curve road at 10 m/s. The orange dot is the target point, and the orange curve is the circular arc to follow.

The central question of this topic is simple: **How far ahead should we look?**

## 2. Problem Formulation

- **Input**: Vehicle state $(x, y, \theta)$, reference path
- **Output**: Steering angle $\delta$
- **Assumption**: No tire slip ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md))

| Symbol | Meaning |
| --- | --- |
| $l_d$ | Lookahead distance |
| $\alpha$ | Angle between vehicle heading and the direction to the target point |
| $R, \kappa$ | Radius and curvature of the circular arc, $\kappa = 1/R$ |
| $L$ | Wheelbase |
| $e, \theta_e$ | Lateral error, heading error |
| $\tau$ | Steering actuator time constant |

## 3. Derivation

**Step 1. Find the radius of the circular arc.** Because the arc is tangent to the vehicle heading at the rear axle, the central angle subtended by the chord $l_d$ is $2\alpha$. From the chord length formula,

$$
l_d = 2R \sin\alpha \quad\Rightarrow\quad \kappa = \frac{1}{R} = \frac{2\sin\alpha}{l_d} \qquad (1)
$$

**Step 2. Convert curvature to steering angle.** From the kinematic bicycle model, $\tan\delta = L\kappa$, so

$$
\delta = \arctan\left(\frac{2L\sin\alpha}{l_d}\right) \qquad (2)
$$

That is the entire Pure Pursuit algorithm.

## 4. Analysis and Predictions

Assuming small errors on a straight road, $\alpha \approx -\theta_e - e/l_d$. Substituting this into Eq. (1) yields

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = v\kappa = -\frac{2v}{l_d}\theta_e - \frac{2v}{l_d^2}e
$$

Combining the two equations gives a second-order system:

$$
\ddot{e} + \frac{2v}{l_d}\dot{e} + \frac{2v^2}{l_d^2}e = 0, \qquad \omega_n = \frac{\sqrt{2} v}{l_d}, \quad \zeta = \frac{1}{\sqrt{2}} \qquad (3)
$$

Notice that the damping ratio is always 0.707 regardless of $l_d$. That means **on an ideal vehicle, looking arbitrarily close never causes instability.** Why, then, does the steering wheel oscillate in practice?

The answer is steering lag. If the steering angle tracks the command with a first-order time constant $\tau$, the characteristic equation becomes third-order:

$$
\tau s^3 + s^2 + \frac{2v}{l_d}s + \frac{2v^2}{l_d^2} = 0
$$

Applying the Routh stability criterion gives the stability condition:

$$
l_d > \tau v \qquad (4)
$$

Because the control command is held constant over each control period $T_c$, an average delay of $T_c/2$ is added. The boundary including this delay has no closed-form expression, but it can be solved numerically; for $\tau = 0.2$ s and $T_c = 0.05$ s, it becomes $l_d > 0.27v$.

> **Predictions**
> 1. The stability boundary is proportional to speed.
> 2. Its slope is not $\tau = 0.2$, but $0.27$ once the control period is included.
> 3. Increasing $l_d$ improves stability at the cost of larger tracking error.

## 5. Implementation

The core lies in four lines of [pure_pursuit.py](pure_pursuit.py).

```python
dx, dy = goal_x - state.x, goal_y - state.y
alpha = np.arctan2(dy, dx) - state.yaw
curvature = 2.0 * np.sin(alpha) / np.hypot(dx, dy)          # Eq. (1)
return 0.0, float(np.arctan(self.wheelbase * curvature))    # Eq. (2)
```

The target point is found by starting at the path point closest to the vehicle and advancing forward until the distance first reaches or exceeds $l_d$. Starting from the closest point prevents selecting a point behind the vehicle that has already been passed.

## 6. Experiments

**Conditions**: Wheelbase 2.7 m, $\tau$ = 0.2 s, control period 0.05 s, constant speed. The full tables are in [results/tables.md](results/tables.md).

### 6.1 Stability Boundary

![Stability boundary](results/stability.png)

The left plot shows the response starting from a 0.5 m lateral offset. At $l_d$ = 1.5 m, the system diverges until steering rate and steering angle limits cap it into a large sustained oscillation.

| v [m/s] | Predicted: Steering Lag Only [m] | Predicted: With Control Period [m] | Measured [m] |
| ---: | ---: | ---: | ---: |
| 5 | 1.00 | 1.35 | 1.31 |
| 10 | 2.00 | 2.70 | 2.61 |
| 15 | 3.00 | 4.06 | 4.01 |
| 20 | 4.00 | 5.41 | 5.31 |

Both Predictions 1 and 2 hold. The prediction that accounts for the control period matches the measured values within about 4%. Ignoring the 0.05 s control period underestimates the required lookahead distance by about 26%.

### 6.2 Tracking Performance

![Tracking performance](results/tracking.png)

Results at v = 10 m/s:

| Scenario | $l_d$ [m] | Lateral Error RMS [m] | Max Lateral Error [m] | Steering Rate RMS [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| Lane Change | 3 | 0.007 | 0.020 | 1.86 |
| Lane Change | 5 | 0.007 | 0.021 | 1.19 |
| Lane Change | 20 | 0.181 | 0.500 | 0.33 |
| S-Curve | 3 | 0.010 | 0.036 | 2.45 |
| S-Curve | 5 | 0.010 | 0.055 | 1.34 |
| S-Curve | 20 | 0.389 | 0.580 | 0.94 |

Prediction 3 holds for $l_d$ = 5 m and above. At 3 m, however, the RMS error does not decrease compared to 5 m, while the steering rate jumps by 1.6–1.8×. Because it sits near the stability boundary (2.6 m), increased oscillation cancels out any tracking gain.

**Takeaway**: Since the stability boundary grows linearly with speed, $l_d$ should also scale with speed. Under these conditions, roughly twice the boundary— $l_d \approx 0.5v$—is a good starting point.

## 7. Limitations

- **Corner cutting**: It only looks at a single target point and ignores the shape of the path in between.
- **Inaccurate at high speeds**: It ignores tire slip. Since the simulated vehicle in these experiments does not slip either, real-world high-speed performance cannot be verified here.
- **Unaware of constraints**: It cannot directly enforce steering limits or ride comfort. This issue is addressed later in MPC.

## 8. Check Questions

1. A vehicle with steering lag $\tau$ = 0.4 s travels at 20 m/s. Ignoring the control period, what is the minimum required $l_d$?

<details><summary>Answer</summary>

From Eq. (4), $l_d > \tau v = 8$ m. If control-period delay is present, it must be even larger.

</details>

2. In Eq. (3), $\zeta$ is independent of $l_d$. Why, then, does increasing $l_d$ make the response smoother?

<details><summary>Answer</summary>

Because $\omega_n = \sqrt{2}v/l_d$ decreases, slowing down the response itself. Moreover, a slower response is less sensitive to steering lag.

</details>

## References

**Papers**

1. R. C. Coulter, [Implementation of the Pure Pursuit Path Tracking Algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/), CMU-RI-TR-92-01, 1992<br>The standard reference concisely summarizing the geometric derivation and the effect of lookahead distance.
2. A. Ollero, G. Heredia, [Stability Analysis of Mobile Robot Path Tracking](https://doi.org/10.1109/IROS.1995.525925), IROS, 1995<br>Stability boundaries as a function of lookahead distance, speed, and delay; directly connects to Section 6.1.
3. S. Macenski, S. Singh, F. Martín, J. Ginés, [Regulated Pure Pursuit for Robot Path Tracking](https://doi.org/10.1007/s10514-023-10097-6), Autonomous Robots, 2023 ([open-access preprint](https://arxiv.org/abs/2305.20026))<br>An extension that regulates speed according to path curvature and obstacles.

**Further Reading**

- Pure Pursuit example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
