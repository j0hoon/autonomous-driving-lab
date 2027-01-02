<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# LQR: CARLA Experiments

> **One-line summary**: Both the value of curvature feedforward and the danger of high gains hold in CARLA. On this car, however, feedforward alone still leaves 4–12 cm of error unless slip angle is also supplied, and high-gain LQR leaves the road not because of command delay, but because **the wheels ramp gradually within each control period**.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · RMS (Root Mean Square)
>
> **Original document**: [LQR](../../../02_control/04_lqr/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/04_lqr/run.py --port 2000` (~5 min). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Entering the first downtown curve (Town10HD) at 10 m/s. Left is an over-tuned LQR that starts oscillating as soon as the curve begins and leaves the road; right is a properly tuned LQR. Recorded with [film_drives.py](film_drives.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| Without curvature feedforward, the car drifts outward on curves | -16, -36, -86 cm at r = 1, 10, 100 | Tire slip makes the car crab through curves |
| Adding feedforward eliminates the error | Under 0.3 cm | Same reason: slip angle is not in the feedforward term |
| Higher gains fail from smaller initial offsets | 0.7 m at r = 0.1, 2.1 m at r = 1 | Wheels are 2.4x faster (146 deg/s) and lag is 0.06 s instead of 0.2 s |

## 2. Test Conditions

- **Vehicle**: Tesla Model 3 at 10 m/s. Gains are computed from the [measured parameters](../../00_vehicle_measurement/README.en.md).
- **Curve**: First curve downtown in Town10HD, radius 51 m near the end (close to the original 50 m). Lateral error is averaged over the final quarter of the curve.
- **Initial offset**: Straight highway in Town04 with empty adjacent lanes allowing offsets up to 3.5 m. Swept across 18 steps starting from 1 cm, recording the first offset that fails. Success criterion matches the original document (within 10 cm for the last 2 s).
- **Controller**: Original `LQR` class unmodified. Unless noted, diagonal entries of $Q$ are $(1, 1, 0)$.
- **Differences from original experiment**: Because this is a real road, curvature is slightly tighter near the curve entry. No traffic; all signals are green.

## 3. Predictions

**Outward drift on curves.** Eq. (6) of the original document assumed $\theta_e = 0$. Because this car needs $\theta_e = \kappa v^2/(cg)$ on a curve, an extra term appears:

$$
e = -\frac{(1 + K_3)\arctan(L\kappa) + K_2\theta_e}{K_1} \qquad (1)
$$

Adding curvature feedforward cancels only the first term:

$$
e = -\frac{K_2}{K_1}\theta_e \qquad (2)
$$

Also subtracting $\theta_e$ from the heading passed to the controller brings it to 0 ([compensation](../06_comparison/README.en.md#3-predictions)).

**Where the wheels stop keeping up.** The wheels turn at most 7.3 deg in one period $T$ = 0.05 s. Once the first command $K_1 e$ exceeds that, LQR's linear model breaks down:

$$
e_{sat} = \frac{\dot{\delta}_{max}T}{K_1} \qquad (3)
$$

> **Predictions**
> 1. Feedback alone drifts by Eq. (1); adding feedforward drifts by Eq. (2); adding slip angle reaches 0.
> 2. Higher gains fail at smaller initial offsets, though faster wheels push the failure threshold farther out than on the original car.
> 3. The very high-gain LQR (q = 100, r = 0.01) leaves the first downtown curve because commands are delayed by one control period.

Prediction 3 was an unverified guess from an earlier version of this document; we test it here.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Effect of Feedforward

![Feedforward](results/feedforward.png)

Dashed lines are formulas, solid lines are CARLA. Values are lateral error [cm]; negative is outward.

| r | Original: Feedback Only | Pred. | CARLA | Original: Feedforward | Pred. | CARLA | + Slip Angle: Pred. | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | -16.1 | -15.1 | -15.1 | 0.0 | -4.8 | -4.4 | 0.0 | -0.1 |
| 10 | -35.7 | -33.3 | -33.0 | 0.1 | -7.4 | -7.6 | 0.0 | -0.2 |
| 100 | -86.1 | -83.4 | -80.9 | 0.3 | -12.2 | -11.2 | 0.0 | 0.1 |

**Prediction 1 holds**, with the largest discrepancy at 2.5 cm. The original claim that "feedforward eliminates curve error" only applied to a non-slipping car. On this car, you must supply **both** things a curve demands: steering angle and slip angle.

The remaining error happens at curve entry: because LQR only sees current curvature, it drifts 4–11 cm when entering. Lookahead [MPC](../05_mpc/README.en.md) wins here.

### 4.2 Why High Gains Are Dangerous

| q, r | $K_1$ | Eq. (3) [m] | Failure Onset, Pred.: Measured Model [m] | CARLA [m] |
| --- | ---: | ---: | ---: | ---: |
| 1, 1 | 0.81 | 0.157 | None up to 3.5 | None up to 3.5 |
| 1, 0.1 | 2.15 | 0.059 | None up to 3.5 | 1.5 |
| 1, 0.01 | 4.90 | 0.026 | 0.4 | 0.2 |
| 1, 0.001 | 8.90 | 0.014 | 0.15 | 0.07 |
| 100, 0.01 | 21.25 | 0.006 | 0.03 | 0.02 |

**Prediction 2 holds.** Unlike the original car failing at 2.1 m for r = 1, this car recovers even from 3.5 m thanks to faster wheels. Still, raising gains triggers the exact same breakdown: the last row fails from just a **2 cm** offset.

However, the model overestimated failure distance by over 1.5x—meaning the model was missing something.

## 5. Why Things Changed

**Prediction 3 is wrong.** Measuring step-steering response shows there is no one-period command delay: for a 1 deg step, the model and CARLA agree to two decimal places from the very first period (if delayed by one period, the first value would be 0). The gap only appears on large turns:

| Step Angle [deg] | Vehicle | After 1 Period [deg] | After 2 Periods | After 3 Periods |
| ---: | --- | ---: | ---: | ---: |
| 1 | CARLA | 0.60 | 0.84 | 0.94 |
| 1 | Measured model | 0.60 | 0.84 | 0.94 |
| 12 | CARLA | 2.81 | 7.14 | 9.71 |
| 12 | Measured model | 4.40 | 8.94 | 10.72 |
| 12 | Ramped-wheel model | 2.76 | 7.73 | 10.24 |

The [measured model](../../twin.py) assumed the wheel jumps 7.3 deg all at once at the **start** of the period, whereas CARLA's wheel turns that 7.3 deg smoothly **throughout** the period. Small commands finish quickly so there is no difference; large commands lag accordingly. Re-running with [ramp.py](ramp.py), which fixes only this detail:

![Cause](results/gain.png)

| Over-Tuned LQR Downtown Drive | First Exceeds 10 cm [m] | Result |
| --- | ---: | --- |
| Measured model | None | Finishes with max 3.0 cm |
| 1-period delayed model | 14 | Departed |
| Ramped-wheel model | 99 | Departed |
| CARLA, four runs | 98, 99, 99, 99 | Departed all 4 times |

The 1-period delayed model diverges on the straight before even reaching the curve. Only the ramped-wheel model departs at the exact same spot as CARLA: the entrance to the first curve. The failure thresholds from Section 4.2 also drop to 1.5 m (r = 0.1) and 0.15 m (r = 0.01), close to CARLA's 1.5 m and 0.2 m.

**We also confirmed this by directly varying wheel speed.** CARLA scales wheel slew rate with max steering angle; changing max angle changes wheel speed:

| Turn per Period [deg] | r = 0.01 Failure, Model [m] | CARLA [m] | r = 0.001, Model [m] | CARLA [m] |
| ---: | ---: | ---: | ---: | ---: |
| 4.2 | 0.1 | 0.15 | 0.05 | 0.05 |
| 5.7 | 0.15 | 0.2 | 0.07 | 0.07 |
| 7.3 (default car) | 0.15 | 0.2 | 0.1 | 0.07 |
| 9.1 | 0.2 | 0.3 | 0.1 | 0.1 |

Slower wheels fail at smaller offsets. A high-gain LQR demands 12 deg of steering even for a 1 cm error; the wheel cannot get there in time, and LQR issues its next command unaware.

**The fix is lowering the gains.** Using the [gains tuned on the model](../06_comparison/README.en.md#2-test-conditions) across both lane changes and curves (q = 1, r = 10) with slip-angle compensation gives 1.3 cm RMS and 6.9 cm max error on the same road. Never pick gains purely for tiny lateral error on one test: **a gain that only wins in untested conditions is not tuning.**

## 6. Limitations

- **Failure boundary is sensitive to initial conditions**: Early runs drifted up to 3 cm sideways during the 35 m acceleration run-up. Fixing that shifted the q = 1, r = 0.1 boundary from 1 m to 1.5 m (reported in the table). Single-step differences are not meaningful.
- **The ramped model is still imperfect**: At 2 and 3 periods after a 12 deg step, it leads CARLA by ~0.5 deg—possibly due to the linear tire assumption, though unverified.
- **Tested only at 10 m/s**: At higher speeds, the same steering moves the car more aggressively, lowering safe gains.
- **Exact state assumed**: Sensor noise penalizes high gains even more harshly.
