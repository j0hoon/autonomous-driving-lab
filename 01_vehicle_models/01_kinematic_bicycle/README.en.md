<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kinematic Bicycle Model

> **One-line summary**: Assuming no wheel slip, compute vehicle motion solely from speed and steering angle.
>
> **Abbreviations**: RK4 (4th-order Runge-Kutta, an integration method named after its two creators) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: None · **Run**: `pip install -e .` at the repository root, then `python 01_vehicle_models/01_kinematic_bicycle/run.py`
>
> **Try it**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/kinematic_bicycle/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/01_vehicle_models/01_kinematic_bicycle/README.md)

![Kinematic bicycle model](../../assets/figures/kinematic_bicycle.svg)

## 1. Intuition

Think about riding a bicycle slowly. Turn the handlebars slightly and you make a wide turn; turn them sharply and you make a tight turn. You do not need to know the vehicle's mass or tire properties, because the wheels simply roll in the direction they point.

A car behaves the same way if we merge its left and right wheels into a single wheel at each axle. Every control experiment in this repository runs on top of this model. That raises a fundamental question we must check first: **does simulation error come from the controller or from the numerical integration method?**

![Animated example](results/animation.gif)

Same model, same time step. Euler's method drifts outside the circle, while the midpoint method stays on the circle.

## 2. Problem Formulation

- **Inputs**: Acceleration $a$, steering command $u$
- **Outputs**: Changes in position $(x, y)$, heading angle $\theta$, speed $v$, and actual steering angle $\delta$
- **Assumptions**: No lateral tire slip, flat road, and left/right wheels lumped into a single track

| Symbol | Meaning |
| --- | --- |
| $(x, y)$ | Position of the rear axle center |
| $L$ | Wheelbase (2.7 m) |
| $R$ | Turning radius |
| $\omega$ | Vehicle yaw rate $\dot{\theta}$ |
| $\tau$ | Steering actuator time constant (0.2 s) |
| $\dot{\delta}_{max}$ | Steering rate limit (60 deg/s) |
| $\Delta t$ | Integration time step |

## 3. Derivation

**Step 1. The rear wheel moves only along the vehicle's heading.** Since there is no slip, the velocity vector points along $\theta$.

$$
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta \qquad (1)
$$

**Step 2. Find the instantaneous center of rotation.** Each wheel rotates about a point on the line perpendicular to its rolling direction. The intersection of the perpendicular lines from the front and rear wheels is the center of rotation, and the two wheels together with this center form a right triangle.

$$
\tan\delta = \frac{L}{R} \qquad (2)
$$

**Step 3. Compute the yaw rate.** Moving at speed $v$ along a circle of radius $R$ yields an angular velocity of $v/R$.

$$
\dot{\theta} = \frac{v}{R} = \frac{v}{L}\tan\delta, \qquad \dot{v} = a \qquad (3)
$$

**Step 4. Add steering actuator lag.** A real steering mechanism cannot follow commands instantaneously and is also rate-limited.

$$
\dot{\delta} = \text{clip}\left(\frac{u - \delta}{\tau}, -\dot{\delta}_{max}, \dot{\delta}_{max}\right) \qquad (4)
$$

## 4. Analysis and Predictions

A computer evaluates Eqs. (1) and (3) in discrete steps of duration $\Delta t$. We can calculate in advance the error accumulated while traversing a circle of radius $R$.

**Euler's method** moves straight for $\Delta t$ along the heading at the **start** of the interval. Because the true average heading lies halfway between the start and end of the step, each step introduces a heading error of $\omega\Delta t/2$. Consequently, the entire circular trajectory rotates about the starting point by that angle. Since the farthest point on the circle from the start is at distance $2R$,

$$
E_{Euler} = 2R \cdot \frac{\omega\Delta t}{2} = v\Delta t \qquad (5)
$$

**The midpoint method** uses the heading at the middle of the interval. The direction is accurate, but stepping straight by the arc length slightly overshoots the chord by a factor of $1 + (\omega\Delta t)^2/24$.

$$
E_{mid} = 2R \cdot \frac{(\omega\Delta t)^2}{24} \qquad (6)
$$

**Steering lag** hits the rate limit in Eq. (4) whenever the difference from the command exceeds $\tau\dot{\delta}_{max}$. Here, that threshold is 0.2 s × 60 deg/s = 12 deg.

> **Predictions**
> 1. Euler's error is proportional to $\Delta t$, whereas the midpoint method's error is proportional to $\Delta t^2$, with magnitudes given by Eqs. (5) and (6).
> 2. Regardless of magnitude, commands of 12 deg or less reach 63% of the target in 0.2 s, whereas larger commands take longer.

## 5. Implementation

The integration methods are in [integrators.py](integrators.py). Euler and midpoint differ by just one line.

```python
# Euler
return pose + dt * derivative(pose, v, steer, wheelbase)

# Midpoint: step halfway to check the heading, then take a full step from the start
half = pose + 0.5 * dt * derivative(pose, v, steer, wheelbase)
return pose + dt * derivative(half, v, steer, wheelbase)
```

The shared vehicle model used by the control chapters is in [adlab/vehicle.py](../../adlab/vehicle.py). It includes Eq. (4) and integrates position and heading using the same midpoint scheme.

## 6. Experiments

Full tables are in [results/tables.md](results/tables.md).

### 6.1 Error Caused by the Integration Method

![Integration error](results/integration.png)

**Condition**: R = 25 m, v = 10 m/s, maximum position error over one full circle

| $\Delta t$ [s] | Euler predicted / measured [m] | Midpoint predicted / measured [m] | RK4 measured [m] |
| ---: | ---: | ---: | ---: |
| 0.005 | 0.050 / 0.050 | 8.3e-06 / 8.3e-06 | 1.5e-11 |
| 0.05 | 0.500 / 0.500 | 8.3e-04 / 8.3e-04 | 2.8e-09 |
| 0.5 | 5.000 / 5.001 | 8.3e-02 / 8.3e-02 | 2.8e-05 |

Prediction 1 holds. In the left plot, the Euler trajectory does not expand—it **rotates**.

This difference actually caused trouble in practice. The control chapter experiments were initially run with Euler integration, and the steady-state error measured on curves kept diverging slightly from analytical predictions. That bias came from the integrator, not the controller. After switching to the midpoint method, all results were re-measured.

Although RK4 is far more accurate, it was not chosen for the shared model. At $\Delta t = 0.005$ s, the midpoint error is already on the order of 0.01 mm, negligible compared to control errors.

### 6.2 Steering Actuator

![Steering response](results/steering.png)

We applied a step steering command and measured the time for the actual steering angle to reach 63% of the command.

| Steering command [deg] | Predicted [s] | Measured [s] |
| ---: | ---: | ---: |
| 5 | 0.200 | 0.200 |
| 12 | 0.200 | 0.200 |
| 30 | 0.317 | 0.317 |

Prediction 2 holds. Larger commands make the actuator respond more slowly. In the control chapters, this is why large initial errors can destabilize a controller.

**Takeaway**: When predictions and experiments disagree, check the simulator before suspecting the controller. A single circle with a known ground truth is enough.

## 7. Limitations

- **Fails at high speeds**: As speed increases, tires slip and the geometry of Eq. (2) breaks down. When and by how much it fails is examined in [Dynamic Bicycle Model](../02_dynamic_bicycle/README.en.md).
- **Ignores friction**: Under this model, a car never slides no matter how fast it takes a sharp corner.
- **No separate left/right wheels**: On a real car, the inner front wheel steers more sharply than the outer wheel. In tight parking maneuvers, this difference must be taken into account.

## 8. Check Questions

1. This vehicle has a steering limit of 35 deg. What is its minimum turning radius?

<details><summary>Answer</summary>

From Eq. (2), $R = L/\tan\delta = 2.7/\tan 35^\circ \approx 3.9$ m. Because this is the radius at the rear axle center, the outer front corner of the vehicle body traces a larger circle.

</details>

2. What is the integration error of Euler's method when driving on a straight road?

<details><summary>Answer</summary>

Zero. When $\omega = 0$, the heading at the start and midpoint of the interval are identical. Therefore, testing only on straight roads will never reveal integrator issues.

</details>

## References

**Papers**

1. R. Rajamani, [Vehicle Dynamics and Control, 2nd ed.](https://doi.org/10.1007/978-1-4614-1433-9), Springer, 2012<br>Standard derivation of the model and the no-slip assumption.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>Prediction error comparison between the two models and the effect of discretization step size.
3. P. Polack, F. Altché, B. d'Andréa-Novel, A. de La Fortelle, [The Kinematic Bicycle Model: A Consistent Model for Planning Feasible Trajectories for Autonomous Vehicles?](https://doi.org/10.1109/IVS.2017.7995816), IEEE Intelligent Vehicles Symposium, 2017 ([Open-access version](https://polytechnique.hal.science/hal-01520869))<br>Up to what lateral acceleration this model remains reliable.

**Further Reading**

- Vehicle model notes in [chhRobotics](https://github.com/CHH3213/chhRobotics)
