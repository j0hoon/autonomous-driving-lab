<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Pure Pursuit: CARLA Experiments

> **One-line summary**: "Looking too close oscillates and looking too far cuts corners" still holds. The stability boundary is about half that of the original car (1.4 m at 10 m/s), but grows faster than linearly with speed and stretches to 1.9 m when starting far off-path.
>
> **Name**: Pure Pursuit — literally chasing a target point ahead on the path.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · PID (Proportional-Integral-Derivative) · RMS (Root Mean Square)
>
> **Original document**: [Pure Pursuit](../../../02_control/02_pure_pursuit/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/02_pure_pursuit/run.py --port 2000` (~7 min; can be split with `--part`). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Driving on the highway (Town04) at 10 m/s. Both cars start 0.5 m off-path. Left looks 1.7 m ahead, oscillates, and leaves the lane; right looks 5 m ahead and smoothly returns. Recorded with [film_pursuit.py](film_pursuit.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| Stability boundary scales proportionally with speed | $l_d > 0.27v$ | Because this car's lag scales with speed, lag times speed behaves closer to $v^2$ |
| Larger $l_d$ improves stability at the cost of larger tracking error | On lane change: 0.7 cm at 5 m, 18.1 cm at 20 m | Tire slip pushes the car outward on curves even at stable $l_d$ |
| $l_d \approx 0.5v$ is a good starting point | Roughly 2x the boundary | The boundary changes |

## 2. Test Conditions

- **Stability boundary**: Same straight highway section and stability criterion as the [PID document](../01_pid/README.en.md#2-test-conditions). Initial offsets: 0.05 m (matching the original experiment) and 0.5 m (10x larger).
- **Tracking performance**: The original lane change is run directly into an adjacent highway lane at 10 m/s. Because the original S-curve is 6 m wide and does not fit inside a road lane, we replaced it with real lanes downtown (Town10HD, 10 m/s) and on the highway (15 m/s).
- **Configurations**: Original Pure Pursuit as-is, and with curve slip-angle compensation subtracting $\kappa v^2/(cg)$ ([Eq. (6) of Controller Comparison](../06_comparison/README.en.md)).
- **Vehicle**: Tesla Model 3, wheelbase 3.005 m. [pure_pursuit.py](../../../02_control/02_pure_pursuit/pure_pursuit.py) is used unmodified.

## 3. Predictions

**Stability boundary.** Plugging this car's yaw lag into the original Eq. (4) $l_d > \tau v$ gives $0.78v^2/(cg)$, or 0.57 m at 10 m/s. Adding control period and tire slip in the [eigenvalue model](../01_pid/README.en.md#3-predictions) predicts 1.40 m—shorter than the original car's 2.7 m because lag is much smaller.

**Curves.** Because the lookahead angle shifts by the slip angle, the car drifts outward per [Eq. (3) of Controller Comparison](../06_comparison/README.en.md):

$$
e = -l_d\frac{\kappa v^2}{cg} \qquad (1)
$$

In the original no-slip model this is 0. Looking farther ahead improves stability, but increases outward drift proportionally.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Stability Boundary

![Stability boundary](results/stability.png)

Shortest stable lookahead $l_d$ [m] when starting 0.05 m off-path.

| v [m/s] | Original | Pred.: Lag Only | Pred.: + Control Period | Pred.: + Tire Slip | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 1.31 | 0.14 | 0.43 | 0.61 | 0.74 |
| 10 | 2.61 | 0.57 | 1.20 | 1.40 | 1.45 |
| 15 | 4.01 | 1.27 | 2.26 | 2.38 | 2.24 |
| 20 | 5.31 | 2.26 | 3.61 | 3.55 | 3.32 |

- **A stability boundary still exists.** The ideal-car calculation claiming any small lookahead is stable fails in CARLA as well.
- **It is no longer strictly proportional to speed.** Quadrupling speed scales the original boundary by 4.1x, vs. 4.5x on this car. Lag alone would predict 16x, but the speed-independent control period dominates at low speeds.
- **The lag-only formula is far too short here too**—over 5x too short at 5 m/s.

### 4.2 Tracking Performance

![Tracking performance](results/tracking.png)

Lateral error RMS [cm] at 10 m/s.

| $l_d$ [m] | Lane Change, Original | Lane Change, CARLA | Downtown, CARLA | Downtown, Slip-Compensated |
| ---: | ---: | ---: | ---: | ---: |
| 3 | 0.7 | 1.1 | 2.8 | 0.4 |
| 5 | 0.7 | 1.9 | 4.6 | **0.3** |
| 8 | 1.7 | 4.1 | 7.5 | 2.0 |
| 12 | 6.2 | 8.8 | 12.8 | 7.6 |
| 20 | 18.1 | 20.3 | 36.8 | 33.1 |

- **Looking farther still increases error.** At $l_d$ = 20 m, downtown curve error reaches 99 cm—enough to cross a 3.5 m lane line.
- **Short lookaheads behave differently.** On the original car, 3 m and 5 m tied. Uncompensated on this car, 3 m wins because the drift in Eq. (1) scales with $l_d$. With slip compensation, they become similar again.
- **Eq. (1) holds up to 8 m.** At the end of the downtown curve, predictions for 3, 5, and 8 m are -4.2, -7.1, and -11.3 cm vs. CARLA's -4.1, -7.0, and -11.1 cm.
- **At 12 and 20 m it misses.** Prediction at 20 m is -28.2 cm, whereas CARLA measures -54.9 cm. The curve is only 75 m long, so the lookahead point already reaches the straight beyond the curve. Extending the curve to 300 m in the model gives -28.5 cm, matching the formula.

## 5. Why Things Changed

**What sets the boundary.** Directly modifying the car in CARLA at 10 m/s, 0.05 m initial offset [m]:

| CARLA Vehicle | Pred. | CARLA |
| --- | ---: | ---: |
| Default | 1.40 | 1.43 |
| Lateral stiffness of all four tires halved | 2.02 | 1.93 |
| Control period doubled to 0.1 s | 1.83 | 1.82 |

**Starting far off-path requires looking farther ahead.** Wheels slew at at most 146 deg/s. When initial error is large, the wheels cannot turn fast enough, adding effective delay. Because the linearized eigenvalue model misses saturation, we simulated the nonlinear model directly [m]:

| v [m/s] | 0.5 m Start, Original Model | Fixed Model | CARLA |
| ---: | ---: | ---: | ---: |
| 5 | 0.90 | 1.05 | 1.05 |
| 10 | 1.76 | 1.96 | 1.94 |
| 15 | 2.34 | 2.65 | 2.74 |
| 20 | 3.34 | 3.54 | 3.73 |

Our [original model](../../twin.py) underestimated every speed by 9–15% because it assumed the wheel jumps instantaneously each control period. Our [fixed model](../../01_vehicle_models/01_kinematic_bicycle/ramped.py), which ramps wheel angle gradually within each period, matches within 0.2 m. That cause was identified in the [Stanley document](../03_stanley/README.en.md#5-why-things-changed), and none of the data here was used to tune it.

**Which $l_d$ to pick.** The original rule $0.5v$ remains safe on this car—more than 2.3x the boundary even from a 0.5 m offset. With slip compensation, 5 m worked best downtown at 10 m/s; without compensation, a slightly shorter lookahead is better.

## 6. Limitations

- **Ground-truth state was used**: Position noise swings the heading toward a close lookahead point sharply, requiring extra margin in practice.
- **Only two starting offsets were tested**: Starting farther than 0.5 m off-path can push the boundary out even further.
- **Boundary precision is 0.02 m**: Repeating the same 10 m/s test gave 1.45 m and 1.43 m.
- **Stiff tires**: $c$ in Eq. (1) is CARLA's value; softer real tires drift outward more.

See [Controller Comparison](../06_comparison/README.en.md) for all five controllers tested side by side on the same roads.
