<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ESKF: CARLA Experiments

> **One-line summary**: Even when integrating CARLA's IMU, drift grows exactly as the original formula predicts (at 50 s: formula 21.40 m, measured 21.41 m). On a straight highway, heading drifts up to 5.3° while position remains just as accurate as on a curvy city route. Ignoring tilt on a hill causes 33 m of drift in 15 s, and losing GNSS for 26 s under an elevated railway causes 21 m of drift.
>
> **Abbreviations**: ESKF (Error-State Kalman Filter) · CARLA (Car Learning to Act, an autonomous driving simulator) · IMU (Inertial Measurement Unit) · GNSS (Global Navigation Satellite System) · NEES (Normalized Estimation Error Squared) · RMS (Root Mean Square) · RMSE (Root Mean Square Error)
>
> **Original document**: [ESKF](../../../04_estimation/04_eskf/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/04_estimation/04_eskf/run.py --port 2000`. Use `--replot` without a server (~2 min)

![CARLA view](results/carla.gif)

Driving over a hill in Town03 and passing beneath an elevated railway. The blue circle on the right is the filter's $2\sigma$ position confidence region. When GNSS drops out under the railway, the circle expands and shrinks immediately upon exiting. Recorded with [film_city.py](film_city.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| With IMU alone, error grows quadratically or cubically with time | 7.70 m at 30 s, matches formula | Sensors come from a physics-engine vehicle, not analytic equations |
| Driving straight leaves heading unobservable, invisible in position | Heading 6.11°; position nearly identical to S-curve | Real roads have hills and slight speed variations |
| During GNSS outage, the filter knows its own error magnitude | 18.02 m actual vs. 17.53 m believed at 30 s | Uses an actual occluded segment on a real city road |
| NEES is slightly above 15 (cause unverified) | 16.3 | Break down and isolate the causes |

The original car drove only on flat ground. Here we also test on a hill whether full 3D attitude is truly necessary.

## 2. Test Conditions

- **City**: Town03, 722 m at 10 m/s. The lane climbs a hill, turns left at the crest, descends, and runs beneath an elevated railway. Total elevation change is 8.1 m
- **Highway**: Straight 651 m stretch in Town04 at 11 m/s, crossing a crest with 10.9 m elevation change
- **Sensors**: CARLA IMU at 0.01 s and GNSS at 1 s, both mounted at the vehicle reference point. Recorded noise-free, with the same noise and bias magnitudes as the original added afterward so the same drive can be evaluated across 60 noise realizations
- **GNSS outage**: CARLA's GNSS still outputs under bridges, so we manually switch it off from 47 s to 73 s while the car is beneath the elevated railway
- **Filter**: Calls the [original code](../../../04_estimation/04_eskf/eskf.py) directly

## 3. Predictions

**Sensor coordinate frame.** CARLA uses a left-handed frame with $+y$ to the right. Flipping the $y$-axis flips only the $y$-component of specific force, whereas rotation flips $x$ and $z$—just like a spinning top reflected in a mirror:

$$
a = \begin{bmatrix} a_x \\
-a_y \\
a_z \end{bmatrix}_{CARLA}, \qquad \omega = \begin{bmatrix} -\omega_x \\
\omega_y \\
-\omega_z \end{bmatrix}_{CARLA} \qquad (1)
$$

An accelerometer measures specific force supporting against gravity, not gravity itself. If a stationary car reads $+9.81$ along $z$, original Eq. (1) applies directly.

> **Predictions**
> 1. IMU readings converted via Eq. (1) match the recorded motion, with mean $z$-acceleration near $+9.81$.
> 2. IMU-only drift matches original Eq. (5): at 50 s, 21.40 m for 0.1° tilt and 35.67 m for 0.01 deg/s gyro bias.
> 3. On the highway, heading error grows beyond the initial 3° while tilt error stays near 0.29°. In the city, curves reduce both.
> 4. Under the elevated railway, the filter's predicted uncertainty matches true error.

Drift from ignoring tilt on a hill was not precomputed analytically.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Verifying Noise-Free Sensors First

| Recording | Max GNSS vs. truth diff [mm] | Accel mean error [m/s²] | Accel RMS error, x / y / z [m/s²] | Gyro RMS error, x / y / z [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| Straight highway | 0.00 | 0.0000 | 0.174 / 0.023 / 0.010 | 0.08 / 0.04 / 0.00 |
| City | 0.00 | 0.0000 | 0.072 / 0.136 / 0.004 | 0.08 / 0.06 / 0.04 |

**Prediction 1 holds.** In the city, correlation between gyro and true angular rate exceeds 0.993 on all three axes, and mean $z$-acceleration is $+9.79$ m/s². A single wrong sign would make the correlation negative.

While unbiased on average, the accelerometer jitters by 0.07–0.17 m/s² step-to-step. The source of this jitter was not investigated.

### 4.2 Running on IMU Alone

![Drift](results/drift.png)

On the highway, turning on one error source at a time. Cells show prediction / CARLA. Because the recording is 59 s (versus 60 s in the original), we compare up to 50 s.

| Error source | Orig: 30 s [m] | 10 s [m] | 30 s [m] | 50 s [m] |
| --- | ---: | ---: | ---: | ---: |
| 0.1 deg tilt | 7.70 | 0.86 / 0.86 | 7.70 / 7.72 | 21.40 / 21.41 |
| 0.01 m/s² accel bias | 4.50 | 0.50 / 0.50 | 4.50 / 4.50 | 12.50 / 12.50 |
| 0.01 deg/s gyro bias | 7.70 | 0.29 / 0.29 | 7.70 / 7.70 | 35.67 / 35.59 |

**Prediction 2 holds.** The largest discrepancy in any cell is 0.08 m. Zero-error baseline integration drifts by 1.30 m at 50 s, which is subtracted in the table.

**Ignoring tilt on a hill** tells a very different story. Integrating a planar (yaw-only) filter on the same city recording gives:

| Time [s] | Elevation [m] | 3D attitude [m] | Assuming flat ground [m] |
| ---: | ---: | ---: | ---: |
| 5 | 0.0 | 0.05 | 0.0 |
| 10 | 1.0 | 0.25 | 3.5 |
| 15 | 6.4 | 0.57 | 32.9 |
| 20 | 8.0 | 0.95 | 89.5 |
| 30 | 2.1 | 2.16 | 206.0 |

On a slope, the accelerometer senses part of gravity along the forward axis. A flat-ground filter integrates this as real acceleration, accumulating bogus velocity over the few seconds up the hill that persists even after returning to flat ground. A single 8 m hill is enough.

### 4.3 Heading Is Unobservable When Driving Straight

![Observability](results/observability.png)

Last 10 s of the 60 s drive, across 60 noise realizations.

| Drive | Position RMSE (per axis) [m] | Heading RMSE [deg] | Filter's believed std [deg] | Tilt RMSE [deg] |
| --- | ---: | ---: | ---: | ---: |
| Orig: constant-speed straight | 0.50 | 6.11 | 6.07 | 0.283 |
| CARLA: straight highway | 0.53 | 5.32 | 5.44 | 0.303 |
| Orig: S-curve | 0.52 | 1.18 | 1.18 | 0.173 |
| CARLA: city | 0.54 | 1.28 | 1.16 | 0.150 |

**Prediction 3 holds.** Even over a hill with slight speed changes, highway heading error grows steadily as before. In the city, heading error drops sharply the moment the car enters a curve. Yet position RMSE differs by only 0.01 m between the two routes. **Accurate position does not imply accurate heading.**

### 4.4 Beneath the Elevated Railway

| Outage duration [s] | Orig: error / believed [m] | CARLA: horizontal pos RMSE [m] | Filter's believed value [m] |
| ---: | ---: | ---: | ---: |
| 0 | 0.70 / 0.79 | 0.83 | 0.85 |
| 5 | 1.62 / 1.73 | 2.74 | 2.84 |
| 10 | 3.18 / 3.21 | 5.92 | 6.00 |
| 20 | - | 14.23 | 14.30 |
| 26 | - | 20.66 | 20.77 |
| 3 s after reacquisition | - | 0.95 | 0.91 |

**Prediction 4 holds.** The filter knows its own error within 5%. However, the error itself reaches 6 m at 10 s—1.9× the original. The original ran 60 s of S-curves to tightly converge heading and biases before turning off GNSS, whereas here GNSS cuts out at 47 s after fewer curves. Whether this explains the difference was not verified separately.

Within 5 s the error exceeds half of a 3.5 m lane width. Long underpasses or tunnels cannot be traversed with GNSS and IMU alone.

## 5. Why It Changed

**Why NEES exceeds 15.** The original document suspected dropped second-order terms without testing them. Here we remove each suspected cause one by one using the same noise seeds. Parentheses show difference from the first column and its standard error.

| Drive | As-is | IMU matched exactly to integration | Tighter initial attitude (3° → 0.6°) | Both |
| --- | ---: | ---: | ---: | ---: |
| Straight highway | 16.4 | 16.2 (-0.1 ± 0.0) | 15.9 (-0.5 ± 0.2) | 15.8 (-0.6 ± 0.2) |
| City | 18.3 | 16.5 (-1.8 ± 0.3) | 18.1 (-0.2 ± 0.2) | 15.9 (-2.4 ± 0.3) |

- **IMU matched to integration** back-calculates IMU readings so 0.01 s integration tracks the recorded trajectory exactly. In the city this alone reduces NEES by 1.8: the jitter from Section 4.1 acts as unmodeled noise on curved roads.
- **Tighter initial attitude** shrinks second-order terms. The effect is small (0.5 on the highway, within error bars in the city), confirming the original suspicion explains only part of the gap.
- Removing both still leaves 15.8 and 15.9. Because the baseline measurement has a standard error of 0.6, the remaining 0.9 is indistinguishable from chance.

**Takeaway**: Once sensor signs and mounting are verified noise-free, ESKF behaves exactly as the equations predict even on a real physics-body IMU. What is observable is still dictated by **the shape of the road**.

## 6. Limitations

- **Co-located sensors**: On a real car, the GNSS antenna sits on the roof while the IMU sits on the floor, requiring a lever-arm term.
- **Synthetic noise and bias**: We added noise ourselves rather than using CARLA's sensor noise settings so magnitudes match the original.
- **Clean GNSS dropout**: Under real overpasses, multipath reflections cause wild jumps before signal is lost.
- **Only two routes**: The 60 trials apply different noise realizations to the same recorded drives.
