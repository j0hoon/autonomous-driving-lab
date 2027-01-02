<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Dynamic Bicycle Model and Tires

> **One-line summary**: Incorporate the fact that tires generate lateral forces through slip to compute vehicle motion at high speeds.
>
> **Abbreviations**: CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kinematic Bicycle Model](../01_kinematic_bicycle/README.en.md) · **Run**: `pip install -e .` from the repository root, then `python 01_vehicle_models/02_dynamic_bicycle/run.py`
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/dynamic_bicycle/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/01_vehicle_models/02_dynamic_bicycle/README.md)

![Dynamic bicycle model](../../assets/figures/dynamic_bicycle.svg)

Angles and vector lengths in the diagram are exaggerated for clarity.

## 1. Intuition

To turn a corner, a car needs a lateral pushing force, and that force comes solely from the tires. Because tires are made of rubber, **they must deform slightly to generate force**. That means the direction the wheel points and the direction it actually moves differ slightly. This angle is called the slip angle.

At low speeds, the required force is small, so the slip angle is negligible. As speed increases, the required force grows, the slip angle grows, and eventually the tire reaches the limit where it can no longer generate additional force. There is one key question we want to answer here: **Up to what point can we trust the kinematic model?**

![Animation example](results/animation.gif)

Both use the same speed and steering angle. The kinematic model traces a circle that requires more force than the friction limit allows, whereas the model with tires turns in a much wider arc.

## 2. Problem Formulation

- **Input**: Front-wheel steering angle $\delta$, longitudinal velocity $v_x$ (constant)
- **Output**: Changes in lateral velocity $v_y$ and yaw rate $r$
- **Assumptions**: Constant longitudinal velocity, front and rear axle loads equal to the static condition, and no lateral load transfer

| Symbol | Meaning | Value |
| --- | --- | ---: |
| $m$ | Mass | 1500 kg |
| $I_z$ | Yaw moment of inertia | 2500 kg m² |
| $l_f, l_r$ | Distance from center of gravity to front and rear axles | 1.2, 1.5 m |
| $C_f, C_r$ | Cornering stiffness of front and rear axles | 90, 100 kN/rad |
| $\mu$ | Friction coefficient | 0.9 |
| $\alpha_f, \alpha_r$ | Slip angle, angle from wheel heading to velocity direction | |
| $F_{yf}, F_{yr}$ | Lateral force on front and rear tires, positive to the left | |
| $r$ | Yaw rate $\dot{\theta}$ | |

Unlike the kinematic model, the reference point is the **center of gravity** rather than the rear axle.

## 3. Mathematical Derivation

**Step 1. Write the equations of motion for lateral force and yaw rotation.** Because they are written in a body-fixed rotating coordinate frame, the $v_x r$ term is added.

$$
m(\dot{v}_y + v_x r) = F_{yf}\cos\delta + F_{yr}, \qquad
I_z\dot{r} = l_f F_{yf}\cos\delta - l_r F_{yr} \qquad (1)
$$

**Step 2. Compute the slip angles.** Because the vehicle is rotating, the front wheel moves an extra $l_f r$ to the left, and the rear wheel moves an extra $l_r r$ to the right.

$$
\alpha_f = \arctan\frac{v_y + l_f r}{v_x} - \delta, \qquad
\alpha_r = \arctan\frac{v_y - l_r r}{v_x} \qquad (2)
$$

**Step 3. Convert slip angle to lateral force.** At small angles, they are proportional.

$$
F_y = -C\alpha \qquad (3)
$$

In a left turn, the slip angle is negative, so the force points to the left.

**Step 4. Add the friction limit.** The actual tire force cannot exceed the product of the friction coefficient and the normal load $F_z$. The simplified magic formula is a curve whose initial slope matches Eq. (3) and whose maximum value is $\mu F_z$.

$$
F_y = -D\sin\left(c_s\arctan\left(\frac{C}{c_s D}\alpha\right)\right), \qquad D = \mu F_z, \quad c_s = 1.3 \qquad (4)
$$

## 4. Analysis and Predictions

In **steady-state cornering**, $\dot{v}_y = \dot{r} = 0$. Eq. (1) determines how the lateral force is shared between the front and rear tires, and substituting into Eqs. (2) and (3) gives the required steering angle.

$$
\delta = \frac{L}{v_x}r + K v_x r, \qquad K = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right) \qquad (5)
$$

The first term is from the kinematic model, and the second term is the tire contribution. $K$ is called the understeer gradient. Rearranging gives

$$
r = \frac{v_x\delta}{L + K v_x^2}, \qquad \frac{r_{kin}}{r} = 1 + \frac{K v_x^2}{L} \qquad (6)
$$

Thus, the kinematic model overestimates the yaw rate by a fraction $K v_x^2/L$, which grows with the **square of the speed**. For this vehicle, $K = 0.00259$ s²/m, so the speed where the error exceeds 10% is

$$
v_x = \sqrt{\frac{0.1L}{K}} \approx 10.2 \text{ m/s} \qquad (7)
$$

There is also an absolute limit on lateral acceleration. Even the combined force of both tires cannot exceed $\mu mg$, so $a_y \leq \mu g = 8.83$ m/s².

> **Predictions**
> 1. At small steering angles, the steady-state yaw rate follows Eq. (6).
> 2. The kinematic model error is 10% at around 10 m/s, and four times as large at 20 m/s.
> 3. Even as the steering angle increases, the lateral acceleration cannot exceed 8.83 m/s². The linear tire model is unaware of this limit.

## 5. Implementation

The core implementation is in [dynamic_bicycle.py](dynamic_bicycle.py). The tire model can be swapped by passing it as a function.

```python
front_slip = np.arctan2(vy + params.front * yaw_rate, vx) - steer          # Eq. (2)
rear_slip = np.arctan2(vy - params.rear * yaw_rate, vx)

peak = params.friction * load                                              # Eq. (4)
return -peak * np.sin(params.shape * np.arctan(stiffness / (params.shape * peak) * slip))
```

Integration uses the midpoint method verified in the [previous topic](../01_kinematic_bicycle/README.en.md) with a step size of 0.001 s.

## 6. Experiments

With the steering angle held fixed, the steady-state values were measured after 8 seconds. The full tables are in [results/tables.md](results/tables.md).

### 6.1 Speed and Kinematic Model Error

![Effect of speed](results/speed.png)

**Conditions**: Steering angle 0.5 deg, magic formula

| v [m/s] | Kinematic [deg/s] | Predicted [deg/s] | Measured [deg/s] | Kinematic Overestimate [%] |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 0.93 | 0.90 | 0.90 | 2.4 |
| 10 | 1.85 | 1.69 | 1.69 | 9.6 |
| 20 | 3.70 | 2.68 | 2.67 | 38.6 |
| 30 | 5.56 | 2.98 | 2.96 | 87.4 |

Predictions 1 and 2 hold. At 30 m/s, the measured value is slightly lower because the larger tire forces push the magic formula away from the linear region.

The right plot reveals another difference. The kinematic model rotates instantaneously when the steering wheel is turned, whereas in reality it takes time for tire forces to build up and rotate the vehicle body. At 30 m/s, the yaw rate overshoots its steady-state value before settling back.

### 6.2 Friction Limit

![Friction limit](results/grip.png)

**Conditions**: v = 15 m/s, steering angle varied from 1 to 10 deg

| Steering Angle [deg] | Kinematic [m/s²] | Linear Tire [m/s²] | Magic Formula [m/s²] |
| ---: | ---: | ---: | ---: |
| 2 | 2.91 | 2.39 | 2.38 |
| 4 | 5.83 | 4.78 | 4.67 |
| 6 | 8.76 | 7.15 | 6.72 |
| 10 | 14.69 | 11.86 | 8.49 |

Prediction 3 holds. At 10 deg, both the kinematic model and the linear tire model produce physically impossible values. Up to 4 deg, even the linear tire model is accurate within 3%, so a linear model is sufficient for everyday driving.

### 6.3 How Far Do the Control Chapter Results Remain Valid?

The default speed in the control chapter is 10 m/s. According to Eq. (7), this is the boundary where the kinematic model error reaches 10% for this vehicle.

- Conclusions up to the default speed largely hold. Feedback compensates for insufficient steering, though curvature-based feedforward falls short by about 10%.
- Experiments at higher speeds should be read as **comparisons in a world where tires do not slip**.

This assessment is based on calculation; experiments directly coupling the controllers to the dynamic model have not yet been performed.

**Summary**: Whether the kinematic model can be trusted is judged by speed and lateral acceleration. When slow and gentle, it is sufficient; when fast, it errs according to Eq. (6); when aggressive, it errs up to the friction limit.

## 7. Limitations

- **Cannot be used at low speeds**: Eq. (2) divides by $v_x$, making computation unstable near standstill. At low speeds, switch to the kinematic model.
- **No acceleration or braking**: Tire friction is shared between longitudinal and lateral forces. Braking in a corner reduces the available lateral force limit.
- **Parameters are hard to know**: Cornering stiffness and the friction coefficient vary with the tire, temperature, and road surface. In practice, they are estimated from driving data.

## 8. Review Questions

1. Loading the trunk heavily shifts the center of gravity rearward. How does $K$ change, and what happens if it becomes negative?

<details><summary>Answer</summary>

$l_r$ decreases and $l_f$ increases, so $K$ in Eq. (5) becomes smaller. When $K < 0$, the vehicle exhibits oversteer. At $v_x = \sqrt{-L/K}$, the denominator of Eq. (6) goes to zero so the yaw rate diverges, and above that speed even straight-line driving becomes unstable.

</details>

2. What is the maximum speed at which a car can round a curve of radius 50 m on dry pavement ($\mu$ = 0.9)? What about on ice ($\mu$ = 0.1)?

<details><summary>Answer</summary>

Since $v^2/R \leq \mu g$, the maximum speed is $\sqrt{0.9 \times 9.81 \times 50} \approx 21$ m/s on dry pavement and $\sqrt{0.1 \times 9.81 \times 50} \approx 7$ m/s on ice. A planner using only a kinematic model is unaware of this difference, so a separate lateral acceleration limit must be enforced.

</details>

## References

**Papers**

1. P. Riekert, T. E. Schunck, [Zur Fahrmechanik des gummibereiften Kraftfahrzeugs](https://doi.org/10.1007/BF02086921), Ingenieur-Archiv, 1940<br>The original paper on the lateral dynamic bicycle model (in German).
2. E. Bakker, L. Nyborg, H. B. Pacejka, [Tyre Modelling for Use in Vehicle Dynamics Studies](https://doi.org/10.4271/870421), SAE Technical Paper 870421, 1987<br>The early original paper on the Magic Formula and the physical meaning of its coefficients.
3. H. B. Pacejka, [Tire and Vehicle Dynamics, 3rd ed.](https://doi.org/10.1016/C2010-0-68548-8), Butterworth-Heinemann, 2012<br>The standard reference presenting understeer and tire saturation within a unified framework.

**Further Reading**

- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012
- J. Kong et al., *Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE Intelligent Vehicles Symposium, 2015
