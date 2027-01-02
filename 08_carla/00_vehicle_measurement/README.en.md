<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA Vehicle Measurement

> **One-line summary**: Don't trust the simulator's car—measure it. With a few measurements, a compact model can mimic that car almost identically.
>
> **Name**: CARLA (Car Learning to Act, an autonomous driving simulator). It runs vehicle physics on top of a game engine.
>
> **Prerequisites**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.en.md), [Dynamic Bicycle Model](../../01_vehicle_models/02_dynamic_bicycle/README.en.md) · **Run**: Start the CARLA 0.9.16 server, run `pip install -e . carla==0.9.16`, then `python 08_carla/00_vehicle_measurement/run.py --port 2000` (~35 s). Without a server, `--replot` regenerates tables and plots from saved measurements.

![Car cornering at a slip angle](../../assets/figures/carla_measurement.svg)

## 1. Intuition

The cars in Chapters 02 through 07 moved according to equations we wrote ourselves. We **chose** a wheelbase of 2.7 m and a steering lag of 0.2 s. We did not define CARLA's car—it has tires and an engine. Before applying the controllers from earlier chapters here, we first need to know what kind of car this actually is.

It is the same as receiving a real vehicle for the first time: park it on a wide flat lot, turn the steering wheel, press the pedals, and record the numbers that come out.

![Animated example](results/animation.gif)

At 25 m/s, the wheel is turned to the same steering angle. Orange is the model built from our measurements, blue is CARLA, and gray is the kinematic model used in earlier chapters. Orange and blue nearly overlap.

## 2. Problem Formulation

- **Target**: `vehicle.tesla.model3` in CARLA 0.9.16, dry flat ground, physics substep 0.005 s
- **Inputs**: Throttle and brake (0–1), steering (-1–1), every 0.05 s
- **Outputs**: Values to populate `VehicleParams` from earlier chapters, plus a lightweight model that stands in for CARLA

CARLA and this repository use different conventions. [bridge.py](../bridge.py) handles all of these conversions.

| | This Repository | CARLA |
| --- | --- | --- |
| Coordinate system | $+y$ to the left | $+y$ to the right |
| Vehicle position | Center of rear axle | Near center of body |
| Steering | Front wheel angle [rad] | Fraction of max angle, inner wheel reference |
| Acceleration | Acceleration [m/s²] | Pedal input level |

| Symbol | Meaning | Value |
| --- | --- | --- |
| $L$ | Wheelbase | 3.005 m |
| $a, b$ | Distance from center of gravity to front and rear axles | $b \approx$ 1.69 m |
| $c$ | Cornering stiffness per 1 N of normal load | 14.07 /rad |
| $\rho$ | Inertia ratio $I_z / (m a b)$ | 0.78 |
| $\alpha$ | Slip angle | |
| $r$ | Yaw rate | |

## 3. Mathematical Derivation

**Step 1. Tire stiffness is proportional to normal load.** CARLA delegates vehicle physics to PhysX. In the public PhysX source code, the lateral stiffness of a single tire is determined by the static load $F_z$ and two parameters (`lat_stiff_value` = 20, `lat_stiff_max_load` = 3). When the load equals the static load,

$$
C = c F_z, \qquad c = 20\left(1 - \frac{1}{3} + \frac{1}{27}\right) = 14.07 \qquad (1)
$$

**Step 2. Front and rear slip equally.** In a steady turn, each axle pushes laterally in proportion to the load it carries. Because stiffness scales by the same ratio, load and mass cancel out, leaving identical front and rear slip angles:

$$
\alpha_f = \alpha_r = -\frac{a_y}{c g} \qquad (2)
$$

When front and rear slip angles are equal, the [understeer gradient](../../01_vehicle_models/02_dynamic_bicycle/README.en.md#4-analysis-and-predictions) is 0. That means the steady-state yaw rate matches the kinematic model $r = v\tan\delta / L$.

**Step 3. Instead, the car crabs through the turn.** Because the rear tires slip by $\alpha_r$, the body points farther inward than its direction of travel. When tracking a path of curvature $\kappa$ exactly, the heading error is

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (3)
$$

**Step 4. Rotation starts with a lag.** Substituting Eq. (1) into the yaw equation of motion produces a first-order lag:

$$
\dot r = \frac{1}{\tau}\left(\frac{v\tan\delta}{L} - r\right), \qquad \tau = \rho\frac{v}{c g} \qquad (4)
$$

In earlier chapters, the steering wheel lagged. In this car, **the body lags, and it lags more at higher speeds.**

## 4. Analysis and Predictions

> **Predictions**
> 1. Steady-state yaw rate matches the kinematic model regardless of speed.
> 2. Rear-wheel slip angle follows Eq. (2)—about 1.25 deg at 3 m/s² lateral acceleration.
> 3. Yaw lag is proportional to speed.

Eqs. (1)–(4) were formulated after a few preliminary runs at 3–15 m/s. Therefore, for Predictions 1 and 3, that speed range is more explanation than independent confirmation. The entire slip-angle dataset and the 20 and 25 m/s runs were measured after formulating the equations. Because $\rho$ could not be computed analytically from parameters alone, it was fitted to measurements.

## 5. Implementation

- [bridge.py](../bridge.py): Sets up roads and vehicles, and converts CARLA state into this repository's `State`
- [twin.py](../twin.py): Lightweight model `Twin` built from Eqs. (1)–(4). Runs without CARLA

Both classes share the same interface, so a controller cannot tell whether it is driving CARLA or the model.

```python
front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
rear = np.arctan(self.rear_vy / self.v)
pull = p.grip_slope * GRAVITY / p.wheelbase              # Eq. (1)
yaw_accel = -pull / p.inertia_ratio * (front - rear)     # Eq. (4)
```

Pedal dynamics are tabulated rather than solved analytically. We drive at 10 pedal settings, record acceleration as a function of speed, and invert the lookup table whenever a target acceleration is requested.

## 6. Experiments

Full tables are in [results/tables.md](results/tables.md).

### 6.1 Cornering

![Cornering](results/turn.png)

**Conditions**: Step steering input chosen to produce roughly 3 m/s² of lateral acceleration.

| v [m/s] | Yaw rate / Kinematic model | Slip angle pred. [deg] | Measured [deg] | Lag $\tau$ [s] | $\tau c g / v$ |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5.4 | 0.996 | -1.46 | -1.76 | 0.053 | 1.36 |
| 10.2 | 0.997 | -1.28 | -1.26 | 0.060 | 0.82 |
| 15.0 | 0.996 | -1.23 | -1.19 | 0.085 | 0.78 |
| 19.8 | 0.994 | -1.21 | -1.16 | 0.112 | 0.78 |
| 24.7 | 0.991 | -1.20 | -1.14 | 0.136 | 0.76 |

- **Prediction 1 holds.** Even at the largest deviation (25 m/s), the error is 0.9%.
- **Prediction 2 holds within 5% at 10 m/s and above, but misses on the first row.** The measurement is 20% larger—not because the car is slow, but because **the steering angle is large**. Reaching 3 m/s² at this speed requires turning the wheels ~20 deg, breaking the small-angle assumption. On a gentle city curve (radius ~51 m) at the same 5 m/s, prediction is 0.202 deg and measurement is 0.200 deg (recorded in [Controller Comparison](../02_control/06_comparison/README.en.md)).
- **Prediction 3 also holds at 10 m/s and above.** The 0.053 s on the first row includes the time needed for the wheels to slew to 20 deg. Measuring the model with the same procedure turns the true 0.031 s into 0.042 s.

Earlier chapters assumed a 0.2 s lag. This car has a 0.06 s lag at 10 m/s—more than three times faster.

### 6.2 Steering

Upon receiving a command, the wheels turn immediately at a constant angular rate: roughly 145–160 deg/s away from center, and **265 deg/s returning toward center**. Earlier chapters assumed 60 deg/s in both directions.

We missed this asymmetry at first. Assuming equal rates in both directions caused the model in [Controller Comparison](../02_control/06_comparison/README.en.md) to predict that PID (Proportional-Integral-Derivative) would oscillate, whereas it ran smoothly in CARLA. Re-measuring revealed the difference.

### 6.3 Limits and Pedals

![Limits and pedals](results/limits.png)

Even turning the wheels 30 deg at 10 m/s, the car corners at 16.9 m/s²—1.7 times gravity. A passenger car on a dry road loses grip around 0.9 g. This happens because CARLA sets tire friction to 3.5. **You cannot test tire-slip loss-of-grip scenarios with CARLA's default car.**

Simply releasing the pedals decelerates the car at 4.1 m/s² at 10 m/s, while full braking reaches 7.4 m/s². Holding constant speed requires keeping throttle around 0.4.

## 7. Limitations

- **Only one vehicle was measured**: Another vehicle requires re-running `run.py`.
- **Sharp steering**: Near 20 deg wheel angle, Eq. (2) is off by 20%. Do not use it for parking or U-turns.
- **Measured on a proving ground**: Only this topic runs on an empty flat plane, because step steering needs open space with nothing to hit. From the next topic onward, we drive in CARLA's cities.
- **Pedal lag is not in the table**: After changing pedal input, acceleration takes about 0.3 s to settle. This is measured separately in [Speed Planning](../03_planning/07_speed_planning/README.en.md#41-plans-do-not-execute-verbatim).
- **Flat ground only**: Hills, wet roads, and bumps were not measured.

In the next experiments, we use this model to [predict the results of 5 controllers first and verify them in CARLA](../02_control/06_comparison/README.en.md).

## 8. Review Questions

1. Cargo is loaded onto the same car, doubling its mass while keeping the front-rear axle weight ratio unchanged. What happens to the heading error in Eq. (3) in CARLA?

<details><summary>Answer</summary>

It does not change. The required lateral force doubles, but by Eq. (1) the cornering stiffness doubles as well. On real tires, stiffness grows more slowly than load, so the error increases.

</details>

2. What is the yaw lag at 30 m/s?

<details><summary>Answer</summary>

From Eq. (4), 0.78 × 30 / (14.07 × 9.81) ≈ 0.17 s. Only at this speed does it approach the 0.2 s assumed in earlier chapters.

</details>

## References

**Papers**

1. A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, [CARLA: An Open Urban Driving Simulator](https://proceedings.mlr.press/v78/dosovitskiy17a.html), Conference on Robot Learning, 2017 ([preprint](https://arxiv.org/abs/1711.03938))<br>The original CARLA paper.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>Measures a real vehicle to compare both models, following the same sequence as this document.

**Further Reading**

- [PhysX 3.4 tire force calculation code](https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/master/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp): Source of Eq. (1)
- [CARLA documentation: Vehicle physics settings](https://carla.readthedocs.io/en/0.9.16/tuto_G_control_vehicle_physics/)
