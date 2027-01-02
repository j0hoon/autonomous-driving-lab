<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PID: CARLA Experiments

> **One-line summary**: "Without a derivative term, it always oscillates" still holds. Two things change: the required derivative gain grows with speed (from 0.021 at 5 m/s to 0.042 at 20 m/s), and on curves the car drifts outward 1.4–2.2x more than the original formula because of tire slip.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · PID (Proportional-Integral-Derivative)
>
> **Original document**: [PID](../../../02_control/01_pid/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/01_pid/run.py --port 2000` (~8 min; can be split with `--part`). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Driving on the highway (Town04) at 10 m/s. Both cars start 20 cm off lane center. Left has no derivative term, oscillates increasingly wildly, and leaves the lane; right settles immediately. Recorded with [film_pid.py](film_pid.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| $k_d$ = 0 is unstable regardless of $k_p$ | Boundary > 0 for every $k_p$ | None |
| Required $k_d$ is slightly above $\tau k_p$ and independent of speed | 0.049 at $k_p$ = 0.2, 10 m/s | Lag in this car is in the body rather than the steering wheel, and scales with speed |
| On curves, the car drifts outward by $\arctan(L/R)/k_p$ | 26.8 cm at $k_p$ = 0.2, radius 50 m | Tire slip angles the body inward |
| Adding an integral term removes the offset | Residual error 0.8 cm | Real curves are short |

## 2. Test Conditions

- **Stability boundary**: A straight 360 m highway section (Town04) with adjacent lanes empty. Starting 0.2 m off-path, a run is judged stable if oscillation amplitude in the last quarter is less than half that in the first quarter (same criterion as the original experiment). Exceeding 1.7 m counts as departure.
- **Finding the boundary**: Binary search between a stable and an unstable gain, running CARLA on every step until bracket width reaches 0.001.
- **Curves**: Downtown (Town10HD) at 10 m/s (radius 51 m) and highway at 15 m/s (radius 91 m), averaged over the final quarter of each curve.
- **Vehicle**: Tesla Model 3, with parameters from [Vehicle Measurement](../../00_vehicle_measurement/README.en.md).
- **Differences from original experiment**: Wheelbase 3.005 m (originally 2.7 m) and slipping tires. Control period 0.05 s and [pid.py](../../../02_control/01_pid/pid.py) are unchanged. Ground-truth simulator state is used.

## 3. Predictions

**Stability boundary.** Substitute this car's yaw lag $0.78v/(cg)$ for $\tau$ in Eq. (4) of the original document. Yet this car has a second lag: even after the body begins rotating, the vehicle's **position** only follows once the tires build lateral force, which takes $v/(cg)$. The proportional term (seeing lateral error) experiences both lags, while the derivative term (seeing heading) sees only the first. Adding the half-period sample-and-hold effect $T/2$ yields a slow-oscillation approximation:

$$
k_d > \left(1.78\frac{v}{cg} + \frac{T}{2}\right)k_p \qquad (1)
$$

Exact values are computed by [margins.py](margins.py) from the discrete-time eigenvalues of the four-state system (lateral error, heading, lateral velocity, yaw rate). That eigenvalue model was formulated before running CARLA and never modified afterward. Eq. (1) is an intuitive approximation written afterward; it matches the eigenvalues only up to 10 m/s and overestimates by up to 1.5x at 20 m/s.

**Upper boundary.** Too large a derivative gain also causes oscillation—something the original document did not cover. The same eigenvalue model predicts upper limits at $k_p$ = 0.2 of 1.41 at 10 m/s and 0.33 at 20 m/s. Here the wheels chatter before the body does, so stability also requires the wheel angle oscillations to decay.

**Steady-state error.** On curves, the body points inward by $\kappa v^2/(cg)$ ([Eq. (4) of Controller Comparison](../06_comparison/README.en.md)). The derivative term misreads this as "heading inward" and unwinds the steering:

$$
e_{ss} = -\frac{\arctan(L\kappa) + k_d v\cdot\kappa v^2/(cg)}{k_p} \qquad (2)
$$

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Stability Boundary

![Stability boundary](results/stability.png)

Minimum required $k_d$ at $k_p$ = 0.2.

| v [m/s] | Original | Pred.: Lag Only | Pred.: + Control Period | Pred.: + Tire Slip | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | - | 0.006 | 0.011 | 0.018 | 0.021 |
| 10 | 0.049 | 0.011 | 0.016 | 0.030 | 0.030 |
| 15 | - | 0.017 | 0.023 | 0.040 | 0.038 |
| 20 | - | 0.023 | 0.030 | 0.043 | 0.042 |

- **$k_d$ = 0 is also unstable in CARLA.** Across all three $k_p$ values and four speeds, the boundary stays strictly above 0.
- **The boundary rises with speed.** Looking at lag alone on the original car made it speed-independent.
- **Plugging only yaw lag into the original formula severely underestimates the boundary.** At 10 m/s it is under 40% of the measured value. Including tire slip matches CARLA within 0.002 across all nine cases at 10 m/s and above.
- **At 5 m/s, CARLA came out 0.003–0.004 higher.** Near the boundary, oscillations decay too slowly to halve within 19 s. Applying the "half amplitude" criterion to the eigenvalue model gives 0.030 at $k_p$ = 0.2; CARLA's 0.021 sits in between.

There is also an upper boundary:

| v [m/s] | Pred. | CARLA |
| ---: | ---: | ---: |
| 10 | 1.41 | 1.50 |
| 15 | 0.59 | 0.64 |
| 20 | 0.33 | 0.36 |

At 10 m/s the usable $k_d$ window spans a factor of 50, shrinking to about 9x at 20 m/s. That is why a high gain chosen at low speed cannot simply be carried onto the highway.

### 4.2 Steady-State Error on Curves

![Steady-state error on curves](results/steady_error.png)

Downtown 10 m/s, $k_d$ = 0.15. Negative is outward. The original experiment had radius 50 m; here it is 51 m.

| $k_p$ | $k_i$ | Original [cm] | Pred.: Original Eq. [cm] | Pred.: Eq. (2) [cm] | CARLA [cm] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.1 | 0 | -53.4 | -58.4 | -79.6 | -80.5 |
| 0.2 | 0 | -26.8 | -29.2 | -39.8 | -39.4 |
| 0.4 | 0 | -13.4 | -14.6 | -19.9 | -19.9 |
| 0.2 | 0.05 | -0.8 | 0 | 0 | -4.1 |

- **Outward drift remains inversely proportional to $k_p$.** However, its magnitude is 1.4x larger than the original formula, and 2.2x larger on the highway at 15 m/s (16.6 cm predicted vs. 36.0 cm in CARLA at $k_p$ = 0.2). Across all six cases without an integral term, Eq. (2) agrees within 2.1 cm.
- **The integral term is not the answer.** After a 7 s curve, 4.1 cm still remained—and once the curve ended, the accumulated windup threw the car **33.3 cm to the opposite side** (vs. 3.6 cm without I). This flaw never showed up in the original experiment's endless circle.

## 5. Why Things Changed

**Stability boundary.** We directly altered the two suspected causes inside CARLA at 10 m/s, $k_p$ = 0.2:

| CARLA Vehicle | Pred. | CARLA |
| --- | ---: | ---: |
| Default | 0.030 | 0.030 |
| Lateral stiffness of all four tires halved | 0.052 | 0.052 |
| Control period doubled to 0.1 s | 0.036 | 0.035 |

Both shift by exactly the predicted amount. At this speed, tires matter far more than control period.

**Steady-state error.** Removing each cause one by one at $k_p$ = 0.2, measured in CARLA [cm]:

| Controller | Downtown 10 m/s | Highway 15 m/s |
| --- | ---: | ---: |
| Original PID | -39.4 | -36.0 |
| + Curvature steering $\arctan(L\kappa)$ | -10.2 | -19.4 |
| + Slip compensation $\theta_e - \kappa v^2/(cg)$ | -0.1 | 0.8 |

Curvature feedforward alone is not enough. The remaining 10–19 cm belongs to tire slip, and compensating for it brings error within 1 cm while cutting exit overshoot from 33.3 cm (with I) to 5.6 cm. Rather than letting an integrator wind up to fight curve offsets, feed the curve and slip in ahead of time.

**Is the original document's advice still safe?** The original advised picking $k_d$ well above $0.25k_p$. Even the largest measured boundary on this car is $0.23k_p$ (20 m/s, $k_p$ = 0.1), so the rule holds up to 20 m/s.

## 6. Limitations

- **The upper $k_d$ boundary was only measured at $k_p$ = 0.2**, and speeds above 20 m/s were not tested.
- **Ground-truth state was used**: With sensor noise, a large $k_d$ chatters the steering well before reaching the stability boundary.
- **Small-error boundary only**: Starting offset was 0.2 m. At large offsets, wheel slew rate saturates; this effect is measured in [Pure Pursuit](../02_pure_pursuit/README.en.md).
- **Stiff tires**: CARLA's tires are [much stiffer than real ones](../../00_vehicle_measurement/README.en.md#63-limits-and-pedals). Softer tires raise the boundary, as seen in row 2 of Section 5.

See [Controller Comparison](../06_comparison/README.en.md) for all five controllers tested side by side on the same roads.
