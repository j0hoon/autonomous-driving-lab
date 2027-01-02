<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kinematic Bicycle Model: CARLA Experiments

> **One-line summary**: The integration error of the midpoint method remains negligible in CARLA (0.1 mm over 2 s). However, the model error caused by the no-slip assumption is thousands of times larger: a 2 s ahead prediction drifts by 0.28 m at 10 m/s and 1.13 m at 25 m/s.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · RK4 (4th-order Runge-Kutta, an integration method named after its two creators)
>
> **Original document**: [Kinematic Bicycle Model](../../../01_vehicle_models/01_kinematic_bicycle/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/01_vehicle_models/01_kinematic_bicycle/run.py --port 2000` (~2 min). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Driving a highway curve (Town04) at 25 m/s. The 3 s predicted trajectories computed from the current speed and wheel angle are drawn on the road: red is the kinematic model, green is the model with tires. Red cuts toward the inside of the lane. Recorded with [film_prediction.py](film_prediction.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| Euler error scales with $\Delta t$, midpoint error with $\Delta t^2$ | 0.5 m and 0.8 mm per lap at 0.05 s step | None; this is a mathematical property of the integrator |
| When prediction is wrong, suspect the simulator's integrator first | Euler bias was genuinely the culprit | CARLA's car slips; even exact integration has model error |
| Steering reaches 63% in 0.2 s, and takes longer above 12 deg | 0.200 s at 5 deg, 0.317 s at 30 deg | CARLA's wheels slew at a constant rate |

## 2. Test Conditions

- **Prediction test**: Uses logs from downtown (Town10HD) at 5 and 10 m/s and highway (Town04) at 15 and 25 m/s. Starting from an instant on a curve, wheel angles and speeds read from CARLA are fed into the model to predict the position 2 s ahead, averaged across all starting points on the curve.
- **Separating errors**: Integrating the same kinematic model very finely with RK4 serves as the reference. Distance between the reference and each integrator is **integration error**; distance between the reference and CARLA is **model error**.
- **Steering test**: Highway straight at 10 m/s with step commands. Sampled at 0.01 s only for this test to capture motion faster than 0.05 s.
- **Vehicle**: Tesla Model 3, wheelbase 3.005 m. Integrators are used verbatim from [integrators.py](../../../01_vehicle_models/01_kinematic_bicycle/integrators.py).

## 3. Predictions

**Model error.** A cornering vehicle's travel direction lies $\kappa v^2/(cg)$ outward from its body heading ([Eq. (3) of Vehicle Measurement](../../00_vehicle_measurement/README.en.md#3-mathematical-derivation)). Because the kinematic model assumes travel aligns with body heading, it drifts inward. After time $T$, the error distance is

$$
E_{model} = \frac{\kappa v^2}{cg} \cdot vT \qquad (1)
$$

**Integration error.** From Eq. (5) of the original document, Euler drifts in heading by $\omega\Delta t/2$ per step, giving $\kappa v\Delta t/2 \cdot vT$ after 2 s. This drift is **outward**.

**The two errors cancel each other.** Because their directions are opposite, Euler should come closest to the real car at the step size where $\kappa v\Delta t/2 = \kappa v^2/(cg)$:

$$
\Delta t^\ast = \frac{2v}{cg} \qquad (2)
$$

That gives 0.145 s at 10 m/s and 0.362 s at 25 m/s. This prediction was made before running CARLA.

**Steering.** If the wheels slew at [146 deg/s](../../00_vehicle_measurement/README.en.md#62-steering), reaching 63% of command $u$ takes $0.63u/146$ s—slower in direct proportion to the command size.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Integration Error vs. Model Error

![Prediction error](results/prediction.png)

Position error 2 s ahead with a 0.05 s model step.

| Road | v [m/s] | Model Error Pred. [m] | CARLA [m] | Euler Integration Error Pred. [m] | Measured [m] | Midpoint [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Downtown, radius 51 m | 5 | 0.04 | 0.04 | 0.024 | 0.024 | 9.6e-06 |
| Downtown, radius 51 m | 10 | 0.28 | 0.28 | 0.098 | 0.097 | 7.9e-05 |
| Highway, radius 90 m | 15 | 0.54 | 0.53 | 0.125 | 0.124 | 8.6e-05 |
| Highway, radius 196 m | 25 | 1.16 | 1.13 | 0.160 | 0.159 | 8.5e-05 |

- **The conclusions about integration remain intact.** Errors match the formulas, and the midpoint method is plenty accurate.
- **However, the order of suspicion flips.** At 10 m/s, model error is roughly 3,500 times larger than midpoint integration error. Switching to RK4 still leaves the distance to CARLA at 0.28 m.
- **There is a step size where the wrong method fits better.** At 10 m/s with a 0.15 s step, Euler is 0.00 m from CARLA while RK4 is 0.28 m off. At 25 m/s with a 0.35 s step, they are 0.07 m vs. 1.13 m—right where Eq. (2) predicted.

That last result does not mean Euler is good. Change the speed and the cancellation vanishes. Choosing a numerical method solely because it matches real logs can trick you into mistaking two cancelling errors for the right answer.

### 4.2 Steering Actuator

![Steering response](results/steering.png)

Time to reach 63% [s].

| Command [deg] | Original Car Wheel | Pred.: This Car Wheel | CARLA: Wheel | Pred.: Body Yaw | CARLA: Body Yaw |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 0.200 | 0.022 | 0.021 | 0.070 | 0.073 |
| 12 | 0.200 | 0.052 | 0.052 | 0.098 | 0.108 |
| 30 | 0.317 | 0.130 | 0.138 | 0.184 | 0.204 |

- **"Larger commands take longer" still holds.** In the original car, rise time stayed constant up to 12 deg; here it scales with command size right from the start.
- **In this car, the body lags more than the wheels.** At 5 deg, the wheel takes 0.021 s while the body takes 0.073 s.
- **The wheel slews linearly:** 149 deg/s away from center and 291–295 deg/s returning toward center.

This last finding exposed a flaw in our shared vehicle model. [twin.py](../../twin.py) assumed the wheel jumps at the start of each 0.05 s control period and holds. As shown in the plot, it actually ramps steadily throughout the period. Body yaw predictions above were computed with [ramped.py](ramped.py), which fixes this. For small routine steering there is no difference; it only surfaces on large turns. How much this shifts stability boundaries is shown in the [Stanley document](../../02_control/03_stanley/README.en.md#5-why-things-changed).

## 5. Why Things Changed

To verify that tire slip is the cause, we fed the exact same inputs into the tire model from [Vehicle Measurement](../../00_vehicle_measurement/README.en.md). Position error 2 s ahead on curves [m]:

| v [m/s] | Kinematic Model | Tire Model |
| ---: | ---: | ---: |
| 5 | 0.04 | 0.003 |
| 10 | 0.28 | 0.008 |
| 15 | 0.53 | 0.006 |
| 25 | 1.13 | 0.012 |

Adding slip eliminates over 90% of the error. Even when predicting an entire road in one shot, the difference is stark: over 524 m of highway at 25 m/s, the kinematic model drifts 18.4 m while the tire model drifts 4.8 m.

**How far can you trust it?** Eq. (1) grows with the cube of speed. To keep 2 s prediction error within 10 cm on a 51 m radius curve, speed must stay under ~7 m/s. Above that, either use the [tire model](../02_dynamic_bicycle/README.en.md) or predict over a shorter horizon.

## 6. Limitations

- **Exact inputs**: Wheel angles and speeds were read directly from the simulator. Real sensor noise adds further drift.
- **Flat roads**: Hills and banked roads were not tested.
- **Small heading errors accumulate over full-road rollout**: We did not investigate where the remaining 4.8 m drift in the tire model comes from.
