<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Dynamic Bicycle Model: CARLA Experiments

> **One-line summary**: While the original car turned less at higher speeds, CARLA's car matches the kinematic model's yaw rate within 1.4% even at 30 m/s. Instead, the body crabs at an angle, causing position drift (0.84 m over 1.5 s at 25 m/s), which the tire model predicts within 2 cm. The friction limit only appears when friction is lowered to a realistic 0.9.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator)
>
> **Original document**: [Dynamic Bicycle Model and Tires](../../../01_vehicle_models/02_dynamic_bicycle/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/01_vehicle_models/02_dynamic_bicycle/run.py --port 2000` (~2 min). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Entering a downtown curve (Town10HD) at 22 m/s. Left is a car with tire friction lowered to 0.9 (dry road level); right is CARLA's default friction of 3.5. The left car cannot hold the curve and slides out. Recorded with [film_grip.py](film_grip.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| The kinematic model overestimates yaw rate proportionally to $v^2$ | 9.6% at 10 m/s, 38.6% at 20 m/s | Front and rear tires slip equally on this car |
| Lateral acceleration cannot exceed $\mu g$ | 8.83 m/s² at $\mu$ = 0.9 | CARLA's default friction is 3.5 |
| A linear tire model suffices for everyday driving | Within 3% up to 15 m/s and 4 deg | None |

## 2. Test Conditions

- **Speed test**: Downtown curve (radius 51 m) at 5–15 m/s and highway curve (Town04, radius 196 m) at 10–30 m/s. Averaged over the second half of each curve.
- **Prediction test**: Starting from an instant on a curve, wheel angles and speeds read from CARLA are fed into the model to predict position 1.5 s ahead (same method as the [previous document](../01_kinematic_bicycle/README.en.md#2-test-conditions)). We used 1.5 s instead of 2 s because the downtown curve is shorter.
- **Steering angle test**: Driving at 15 m/s on a straight highway, holding a fixed steering angle for 1 s into an empty adjacent lane.
- **Friction limit test**: Entering the start of a downtown curve (radius 40 m) at 14–24 m/s with the same controller throughout. Stopped if the vehicle departs the lane by 3 m.
- **Vehicle**: Tesla Model 3. Stiffness $c$, yaw lag, and center of gravity are taken straight from [Vehicle Measurement](../../00_vehicle_measurement/README.en.md) with no re-fitting.
- **Difference from original experiment**: The original held a constant steering angle; the speed test here tracks actual road curves.

## 3. Predictions

**Yaw rate.** Plugging this car's understeer gradient into Eq. (6) of the original document: because front and rear stiffness scale with normal load, the [understeer gradient is 0](../../00_vehicle_measurement/README.en.md#3-mathematical-derivation), so kinematic overestimation is 0% at all speeds.

**Slip angle and position.** That does not mean the kinematic model is right. The body points inward by $\kappa v^2/(cg)$ relative to its velocity vector. After time $T$, the position error is

$$
E = \frac{\kappa v^2}{cg} \cdot vT \qquad (1)
$$

**Friction limit.** The limiting speed for a curve of radius 40 m is $\sqrt{\mu g R}$: 18.8 m/s at friction 0.9, and 37.1 m/s at friction 3.5.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Speed and Kinematic Model Error

![Effect of speed](results/speed.png)

| Road | v [m/s] | Overestimation, Original [%] | Pred. [%] | CARLA [%] | Slip Angle Pred. [deg] | CARLA [deg] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Downtown | 5.0 | 2.4 | 0 | 0.0 | 0.20 | 0.20 |
| Downtown | 10.0 | 9.6 | 0 | -0.3 | 0.79 | 0.77 |
| Downtown | 14.9 | 21.6 | 0 | -1.3 | 1.74 | 1.74 |
| Highway | 20.0 | 38.6 | 0 | 0.6 | 0.85 | 0.80 |
| Highway | 24.9 | 60.5 | 0 | 1.0 | 1.31 | 1.25 |
| Highway | 29.5 | 87.4 | 0 | 1.4 | 1.84 | 1.78 |

The original experiment column lists values at 5, 10, 15, 20, 25, and 30 m/s.

- **"Turns less at higher speed" does not appear on this car.** Across all runs, yaw rate stays within 1.4%. The original conclusion isn't wrong—this car simply has a near-zero understeer gradient.
- **Slip angle grows with $v^2$.** All eight runs agree with predictions within 0.06 deg.

Position error 1.5 s ahead [m]:

| Road | v [m/s] | Pred.: Eq. (1) | Kinematic Model | Tire Model |
| --- | ---: | ---: | ---: | ---: |
| Downtown | 10.0 | 0.21 | 0.21 | 0.005 |
| Downtown | 14.9 | 0.71 | 0.71 | 0.019 |
| Highway | 24.9 | 0.86 | 0.84 | 0.001 |
| Highway | 29.5 | 1.43 | 1.42 | 0.016 |

**Even when yaw rate matches, position is wrong.** Comparing yaw rate alone makes the kinematic model look flawless for this car. Meanwhile, the tire model—using parameters measured on flat open ground—predicts real road curves within 2 cm.

### 4.2 Friction Limit

![Friction limit](results/grip.png)

Lateral acceleration at 15 m/s [m/s²]. Because the original experiment had a different wheelbase and stiffness, values differ at the same steering angle.

| Steering Angle [deg] | Original, $\mu$ = 0.9 | Kinematic Model | CARLA, Default $\mu$ = 3.5 | CARLA, $\mu$ = 0.9 |
| ---: | ---: | ---: | ---: | ---: |
| 2 | 2.38 | 2.60 | 2.59 | 2.59 |
| 4 | 4.67 | 5.18 | 5.16 | 5.12 |
| 6 | 6.72 | 7.70 | 7.66 | 7.39 |
| 8 | 8.12 | 10.14 | 10.07 | 8.80 |
| 10 | 8.49 | 12.48 | 12.36 | 9.20 |

- **The default CARLA car hits no limit in this range.** Even at 10 deg, it differs from the kinematic model by only 1%.
- **Lowering friction to 0.9 reveals the limit.** Saturation bends off from 8 deg onward. At 10 deg it reaches 9.20 m/s², 4% above $\mu g$ = 8.83; we did not investigate why.
- **"Linear up to 4 deg" still holds.** Even at $\mu$ = 0.9, the gap from the kinematic model is only 1.2%.

Maximum lane departure on the downtown curve [m]:

| Speed [m/s] | Required Lateral Accel. [m/s²] | CARLA, $\mu$ = 3.5 | CARLA, $\mu$ = 0.9 |
| ---: | ---: | ---: | ---: |
| 14 | 4.9 | 0.05 | 0.19 |
| 16 | 6.4 | 0.09 | 0.61 |
| 18 | 8.1 | 0.19 | Departed |
| 20 | 10.0 | 0.33 | Departed |
| 24 | 14.4 | 0.83 | Departed |

- **The predicted 18.8 m/s limit was slightly optimistic.** At $\mu$ = 0.9, the car already departs at 18 m/s.
- We ran this test twice; all 12 runs matched within 3 cm of maximum departure.

## 5. Why Things Changed

**Why departure happens before the steady-state limit.** $\sqrt{\mu g R}$ only checks equilibrium once tires are already generating maximum force. We added a friction-limited tire ([sliding.py](sliding.py)) to the model and ran it with the same controller [m]:

| Speed [m/s] | $\mu$ = 0.9, Model | $\mu$ = 0.9, CARLA |
| ---: | ---: | ---: |
| 14 | 0.16 | 0.19 |
| 16 | 0.40 | 0.61 |
| 18 | 2.05 | Departed |
| 20 | Departed | Departed |

The model also drifts 2.05 m off-lane at 18 m/s. Near saturation, generating the same force requires a much larger slip angle, so the car slides outward while building up that slip angle at the abrupt start of the curve. We did not investigate the remaining gap. Because this model was built after seeing the CARLA results, it is an explanation rather than a prior prediction.

**Which model to use.** To test slippery roads with CARLA's default car, lower tire friction first. Never transfer safe speeds obtained under default settings to a real vehicle: on a 40 m radius curve, the default car makes it around at 24 m/s, whereas dry-road friction cannot even hold 18 m/s.

## 6. Limitations

- **Only one zero-understeer car was tested**: Real passenger cars typically understeer (front slips more), making them closer to the original document's conclusions.
- **Only friction was lowered**: Stiffness was left unchanged, so this does not mimic wet or icy tires.
- **Limit resolution is 2 m/s**: We did not pinpoint where between 16 and 18 m/s departure begins.
- **No braking in curves**: Combined braking and cornering (friction circle sharing) was not tested.
