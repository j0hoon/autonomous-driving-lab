<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Stanley: CARLA Experiments

> **One-line summary**: The conclusion that convergence time is $1/k$ regardless of speed holds in CARLA (2.00 s at all three speeds). On curves, the opposite happens: instead of the rear axle tracking 8.8 cm inward, it drifts 9.6 cm outward at 10 m/s. Measuring the stability boundary also uncovered a flaw in our shared vehicle model.
>
> **Name**: Stanley — the Stanford University autonomous vehicle that won the 2005 DARPA Grand Challenge in the desert.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · DARPA (Defense Advanced Research Projects Agency) · LQR (Linear Quadratic Regulator) · PID (Proportional-Integral-Derivative)
>
> **Original document**: [Stanley](../../../02_control/03_stanley/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/03_stanley/run.py --port 2000` (~8 min; can be split with `--part`). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Driving on the highway (Town04) at 10 m/s. Both cars start 0.5 m off-path. Left uses too high a gain, oscillates, and departs the lane; right uses $k$ = 2 and settles smoothly. Recorded with [film_stanley.py](film_stanley.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| Front-axle error decays with time constant $1/k$ regardless of speed | 1.90–2.00 s at $k$ = 0.5 | Tire slip means the car does not move strictly where the front wheels point |
| Higher speeds shrink the usable gain | 24 at 5 m/s, 4.7 at 25 m/s | Lag in this car is much smaller |
| On curves, the rear axle cuts inward by $L^2/(2R)$ | 6.9 cm at $R$ = 50 m | The body crabs at a slip angle when cornering |

## 2. Test Conditions

- **Convergence time**: Highway straight (Town04), $k$ = 0.5, starting 0.5 m off-path. Time for front-axle error to fall to $1/e$ of its initial value.
- **Stability boundary**: Same straight and stability criterion as the [PID document](../01_pid/README.en.md#2-test-conditions). Because high gains make the wheels chatter before the body, wheel angle must also decay below half amplitude to count as stable. Initial offsets: 0.05 m (matching original) and 0.5 m (10x larger).
- **Curves**: $k$ = 1. Intersection left turn (Town10HD, radius 19 m), downtown (radius 51 m), and highway (Town04, radius 91 m), averaged over the final quarter of each curve.
- **Vehicle**: Tesla Model 3, wheelbase 3.005 m. [stanley.py](../../../02_control/03_stanley/stanley.py) is used unmodified.

## 3. Predictions

**Convergence time.** The slowest mode of the [eigenvalue model](../01_pid/README.en.md#3-predictions) including lag and tire slip has a time constant of 1.89–1.97 s—practically identical to $1/k$ = 2 s.

**Stability boundary.** Plugging this car's yaw lag into the original Eq. (4) predicts unconditional stability up to 20 m/s. Adding control period and tire slip in the eigenvalue model predicts 51 at 5 m/s and 32 at 25 m/s.

**Curves.** Because Stanley feeds the entire heading error into steering, it tries to zero out the slip angle $\theta_e = \kappa v^2/(cg)$ that cornering actually requires. The front axle settles at $-(v/k)\theta_e$ and the rear axle at ([Eq. (5) of Controller Comparison](../06_comparison/README.en.md)):

$$
e = \frac{L^2\kappa}{2} - \left(\frac{v}{k} + L\right)\frac{\kappa v^2}{cg} \qquad (1)
$$

The first term is the original conclusion; the second is new. Because the second term grows with $v^3$, the sign flips at higher speeds.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Convergence Time and Stability Boundary

![Convergence and stability boundary](results/stability.png)

| v [m/s] | Original [s] | Pred. $1/k$ [s] | CARLA [s] |
| ---: | ---: | ---: | ---: |
| 5 | 1.90 | 2.00 | 2.00 |
| 10 | 2.00 | 2.00 | 2.00 |
| 15 | 1.95 | 2.00 | 2.00 |

**Dividing by speed works identically in CARLA.** The curves for all three speeds overlap.

Maximum stable gain [1/s]:

| v [m/s] | Original | Pred.: Lag Only | Pred.: + Tire Slip | CARLA, 0.05 m Start | CARLA, 0.5 m Start |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 24.0 | Always stable | 51.4 | 30.5 | 25.9 |
| 10 | 12.6 | Always stable | 42.3 | 30.8 | 16.8 |
| 15 | 7.5 | Always stable | 38.2 | 32.9 | 17.0 |
| 20 | 5.6 | Always stable | 35.1 | 31.9 | 16.8 |
| 25 | 4.7 | 47.4 | 32.1 | 31.0 | 15.4 |

- **"Looking only at lag gives the wrong answer" still holds.** Eq. (4) claims unconditional stability up to 20 m/s, yet every speed has a limit.
- **"Faster shrinks the gain" does not appear.** From a 0.05 m offset, the limit stays at 30.5–32.9 regardless of speed.
- **The eigenvalue prediction missed**—1.7x too high at 5 m/s and 1.4x too high at 10 m/s. We diagnose why in Section 5.

### 4.2 Rear Axle on Curves

![Curves](results/curve.png)

Rear-axle lateral error [cm] at $k$ = 1. Positive is inward.

| Road | v [m/s] | R [m] | Pred.: Original Eq. | Pred.: Eq. (1) | CARLA | CARLA Front Axle |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Intersection left turn | 5 | 19 | 24.0 | 16.3 | 16.4 | -4.7 |
| Downtown | 5 | 51 | 8.8 | 6.0 | 6.0 | -1.7 |
| Downtown | 10 | 51 | 8.8 | -9.6 | -9.6 | -14.2 |
| Highway | 15 | 91 | 5.0 | -27.4 | -26.2 | -25.9 |

The original conclusion holds **only at low speeds**. At 5 m/s the rear cuts inward; from 10 m/s onward it drifts outward, and even the front axle leaves the path. Eq. (1) matches all four cases within 1.2 cm.

## 5. Why Things Changed

**Curves.** Subtracting $\kappa v^2/(cg)$ from the heading error ([Eq. (6) of Controller Comparison](../06_comparison/README.en.md)) restores the original behavior [cm]:

| Road | v [m/s] | Pred. $L^2\kappa/2 - L\theta_e$ | CARLA | CARLA Front Axle |
| --- | ---: | ---: | ---: | ---: |
| Intersection left turn | 5 | 21.1 | 21.3 | 0.4 |
| Downtown | 5 | 7.7 | 7.7 | 0.0 |
| Downtown | 10 | 4.6 | 5.0 | 0.3 |
| Highway | 15 | -0.4 | 0.7 | 1.0 |

The front axle sits right back on the path.

**Stability boundary.** We tested candidate causes for the large prediction mismatch one by one:

1. **Is it the road?** No. Running the model on CARLA's actual lane gives a 10 m/s boundary of 49.0, matching 48.7 on a perfect straight.
2. **Does the car have a constant extra delay?** No. Adding delay to bring Stanley's boundary down to 31 breaks the already-accurate [upper PID boundary](../01_pid/README.en.md#41-stability-boundary).
3. **Does the body behave differently under fast steering?** No. Sinusoidal steering of 1.5 deg from 1–5 Hz matches the model's yaw-rate amplitude within 3% and phase within 1 deg. Lowering the center of gravity by 0.45 m barely moves the boundary (30.8 to 31.9).
4. **Does it differ only on large turns?** Yes. Applying a step steering input and dividing yaw rate after one period (0.05 s) by command size:

| Command [deg] | Original Model | Fixed Model | CARLA |
| ---: | ---: | ---: | ---: |
| 0.5 | 2.01 | 2.01 | 2.03 |
| 2 | 2.01 | 1.89 | 1.89 |
| 8 | 1.83 | 1.15 | 1.17 |

Our [original model](../../twin.py) assumed the wheel jumps instantaneously at the start of the control period. In reality, it [ramps gradually within the period](../../01_vehicle_models/01_kinematic_bicycle/README.en.md#42-steering-actuator). The [fixed model](../../01_vehicle_models/01_kinematic_bicycle/ramped.py) advances the wheel angle on every physics substep, keeping the exact same slew rate without fitting anything to the stability boundary:

| v [m/s] | 0.05 m: Original Model | Fixed Model | CARLA | 0.5 m: Original Model | Fixed Model | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 62.1 | 31.0 | 30.5 | 60.2 | 28.7 | 25.9 |
| 10 | 48.7 | 30.1 | 30.8 | 25.4 | 16.1 | 16.8 |
| 15 | 43.8 | 31.0 | 32.9 | 21.6 | 15.3 | 17.0 |
| 20 | 40.4 | 31.9 | 31.9 | 22.6 | 14.7 | 16.8 |
| 25 | 37.5 | 31.7 | 31.0 | 24.4 | 14.9 | 15.4 |

Predictions now fall within 6% at 0.05 m start and 13% at 0.5 m start. Doubling the control period to 0.1 s halves the boundary to 16.5—matching the fixed model's 16.1. At high gains, even small errors saturate wheel slew rate, so the boundary is set not by vehicle yaw lag, but by **wheel slew rate and control period**.

That same assumption explained another mystery. In [Controller Comparison](../06_comparison/README.en.md), an overly aggressive LQR left the road in CARLA while staying fine in the model. With the fixed model, that LQR also departs at 99 m—matching CARLA's 98–99 m.

**Which $k$ to pick.** The original advice $k$ = 1–2 remains solid—more than 7x below even the worst-case boundary of 15.4.

## 6. Limitations

- **Ground-truth state was used**: Because $\theta_e$ goes straight into steering, heading noise feeds directly into the wheel.
- **The boundary depends on starting offset**: Only 0.05 m and 0.5 m were measured; larger offsets can push it lower.
- **The fixed model is still imperfect**: At 0.5 m start, it underpredicts the 15 and 20 m/s boundaries by 10–13% for reasons not yet investigated.
- **Repeatability varies slightly**: Repeating 10 m/s gave 30.8 and 32.4 at 0.05 m start, and 16.8 twice at 0.5 m start. Differences of 1–2 are not meaningful.
- **Scope of root-cause checks**: Checks 1 and 3 were run only at 10 m/s; check 2 was evaluated only with the eigenvalue model and not tabulated.

See [Controller Comparison](../06_comparison/README.en.md) for all five controllers tested side by side on the same roads.
