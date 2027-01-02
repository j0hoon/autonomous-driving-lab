<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Controller Comparison: CARLA Experiments

> **One-line summary**: Porting Chapter 02's five controllers as-is causes all five to drift outward on CARLA curves (up to 24 cm), making rankings meaningless. Compensating for this car's slip angle and retuning brings all five back to center, leaving differences only at curve entries.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · PID (Proportional-Integral-Derivative) · LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · RMS (Root Mean Square)
>
> **Original document**: [Controller Comparison](../../../02_control/06_comparison/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/06_comparison/run.py --port 2000` (~2 min). Without a server, `--replot` regenerates tables and plots from saved logs, and `--tune` re-runs tuning.

![CARLA view](results/carla.gif)

Top-down view of PID taking the first downtown curve (Town10HD) at 10 m/s. The white line ahead and behind the car is the reference path. Left uses Chapter 02 as-is, leaving the path offset from vehicle center; right adds curve and slip compensation and stays centered on the line. Recorded with [film_drives.py](film_drives.py).

Individual controller experiments live in [PID](../01_pid/README.en.md), [Pure Pursuit](../02_pure_pursuit/README.en.md), [Stanley](../03_stanley/README.en.md), [LQR](../04_lqr/README.en.md), and [MPC](../05_mpc/README.en.md). Here we put all five on the same roads.

## 1. What to Verify

| Original Conclusion | Original Experiment Value (S-curve, Lateral RMS) | Why It May Change in CARLA |
| --- | --- | --- |
| Under robust tuning, MPC is the most accurate | MPC 0.5 cm; LQR & Pure Pursuit 1.2 cm | The car assumed by the controller no longer matches the real car's equations |
| PID is the least accurate | 5.3 cm | PID does not know road curvature, and real road curves are long |
| All five recover from a 1 m initial offset | RMS 15–17 cm | Wheels are faster and the lag mechanism is different |

## 2. Test Conditions

| Road | Map | Length | Speed | First Long Curve |
| --- | --- | ---: | ---: | ---: |
| Downtown | Town10HD | 340 m | 5, 10 m/s | Radius 51 m near the end |
| Highway | Town04 | 530 m | 15 m/s | Radius ~90 m |

- **Vehicle**: Tesla Model 3. Every configuration uses the [measured parameters](../../00_vehicle_measurement/README.en.md) for design; Chapter 02 controller code is unmodified.
- **Metric**: Rear-axle lateral error, starting both on-path and 1 m to the left.
- **Differences from original experiment**: Real city/highway maps and slipping tires. No other traffic; all lights are green.

| Configuration | Gains | Curve Slip Heading Error | PID Curvature Steering |
| --- | --- | --- | --- |
| Chapter 02 as-is | Chapter 02 robust tuning | Unknown | None |
| Compensated & tuned | Re-tuned per speed on this car's model | Subtracted via Eq. (1) | Adds $\arctan(L\kappa)$ |

Tuning was performed on the [measured model](../../twin.py) over a lane change and a 60 m radius curve—excluding both test roads—using the same scoring metric as Chapter 02.

## 3. Predictions

Because tires slip, the car must point inward on a curve ([derivation](../../00_vehicle_measurement/README.en.md#3-mathematical-derivation)):

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (1)
$$

![Car pushed off the reference path](../../../assets/figures/carla_controllers.svg)

Each controller treats this slip angle as heading error to be removed, settling slightly off-path where heading correction balances lateral error correction. The steady-state offset can be solved by hand for each controller (derivations appear in the individual documents):

| Controller | Steady-State Lateral Error on Curves | Eq. |
| --- | --- | ---: |
| [LQR](../04_lqr/README.en.md) | $e = -\dfrac{k_\theta}{k_e}\theta_e$ | (2) |
| [Pure Pursuit](../02_pure_pursuit/README.en.md) | $e = -l_d\theta_e$ | (3) |
| [PID](../01_pid/README.en.md) | $e = -\dfrac{\arctan(L\kappa) + k_d v\theta_e}{k_p}$ | (4) |
| [Stanley](../03_stanley/README.en.md) | $e = -\left(\dfrac{v}{k} + L\right)\theta_e + \dfrac{L^2\kappa}{2}$ | (5) |
| Compensation: heading passed to controller | $\theta_e \leftarrow \theta_e - \dfrac{\kappa v^2}{cg}$ | (6) |
| Compensated Stanley | $e = \dfrac{L^2\kappa}{2} - L\theta_e$ | (7) |

**The more a controller weights heading over lateral error, the farther outward it drifts.** Curvature in Eq. (6) is read from the path rather than computed from measured yaw rate, because feeding yaw rate back weakens damping.

> **Predictions**
> 1. Unchanged Chapter 02 controllers drift by Eqs. (2)–(5).
> 2. Applying Eq. (6) brings all controllers except Stanley to 0, and Stanley to Eq. (7).
> 3. The measured model accurately predicts CARLA's lateral error RMS.

MPC was predicted by simulating the model rather than in closed form. Eqs. (1)–(5) were first checked on a flat circle before driving the two roads. Eq. (7) is an exception: road results revealed that our first compensation draft accidentally shifted Stanley's front-axle reference point too, so Eq. (7) was written after fixing that bug.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Steady-State Offset Inside Curves

Mean lateral error [cm] over the last quarter of the first long curve. Positive is inward.

| Controller | 10 m/s As-Is, Pred. | CARLA | 15 m/s As-Is, Pred. | CARLA | 10 m/s Comp., Pred. | CARLA | 15 m/s Comp., Pred. | CARLA |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | -23.1 | -22.9 | -24.5 | -23.9 | 0.0 | -0.2 | 0.0 | 0.6 |
| Pure Pursuit | -8.5 | -8.3 | -10.8 | -10.5 | 0.0 | 0.1 | 0.0 | 0.4 |
| Stanley | -2.5 | -2.4 | -13.9 | -13.2 | 4.6 | 4.7 | -0.4 | 0.1 |
| LQR | -7.3 | -7.5 | -10.5 | -10.1 | 0.0 | -0.2 | 0.0 | 0.4 |
| MPC | - | -7.5 | - | -10.3 | - | -0.2 | - | 0.5 |

**Predictions 1 and 2 hold.** Hand-derived formulas match CARLA within 1 cm.

### 4.2 Full Road

![Lateral error for both configurations](results/comparison.png)

Solid lines are CARLA, dashed lines are the model (note different vertical scales left vs. right). Table shows lateral error RMS [cm]:

| Controller | Original: S-curve, 10 m/s | 5 m/s As-Is | 5 m/s Comp. | 10 m/s As-Is | 10 m/s Comp. | 15 m/s As-Is | 15 m/s Comp. |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 5.3 | 10.7 | 0.4 | 14.6 | 1.5 | 14.0 | 1.2 |
| Pure Pursuit | 1.2 | 2.5 | 0.6 | 5.5 | **0.3** | 6.4 | 0.6 |
| Stanley | 2.7 | 4.6 | 5.1 | 1.4 | 3.0 | 7.7 | 0.6 |
| LQR | 1.2 | 1.2 | 0.4 | 4.8 | 1.3 | 6.2 | 1.2 |
| MPC | **0.5** | 1.1 | **0.3** | 4.8 | 0.7 | 6.2 | 0.8 |

- **Prediction 3 holds.** Across 60 drives, model-vs-CARLA gap has a median of 0.15 cm (2.2%) and a max of 0.53 cm.
- **"MPC is most accurate" disappears when ported unchanged.** At 10 m/s, LQR and MPC tie at 4.8 cm because slip-induced drift dwarfs the difference between them.
- **Stanley winning at 10 m/s as-is is a coincidence.** The two terms of Eq. (5) happen to cancel at that speed; at 5 m/s it cuts inward and at 15 m/s it drifts outward. Once compensated, it behaves as designed—keeping the front axle on path while the rear cuts inward per Eq. (7).
- **PID came last only because it ignored curvature.** Adding the curvature term puts it on par with LQR.
- **After compensation, differences live at curve entries.** Map curves begin almost without transition spirals: lookahead Pure Pursuit and MPC peak at 2–4 cm, whereas current-curvature PID and LQR peak at 7–8 cm (at 10 m/s).

### 4.3 Starting 1 m Off-Path

Settling time until lateral error enters and stays within 10 cm for 2 s:

| Controller | 10 m/s As-Is [s] | Overshoot [cm] | 10 m/s Comp. [s] | Overshoot [cm] | 15 m/s Comp. [s] | Overshoot [cm] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 1.1 | 1 | 1.0 | 6 | 0.9 | 1 |
| Pure Pursuit | 1.8 | 11 | 1.6 | 13 | 1.9 | 21 |
| Stanley | 1.5 | 0 | 1.5 | 0 | 0.9 | 4 |
| LQR | 1.6 | 11 | 0.9 | 10 | 1.5 | 19 |
| MPC | 1.5 | 10 | 1.6 | 11 | 1.5 | 24 |

All five recover within 2 s, matching the original conclusion. Running Chapter 02 unchanged at 15 m/s takes over 10 s only because a curve starts immediately and holds the uncompensated car more than 10 cm off-path until the curve ends.

## 5. Why Things Changed

A single factor—slip angle—explained the discrepancy. Adding the one-line Eq. (6) eliminates the drift. Controller code stays untouched, wrapped externally by `Compensated` in [twin.py](../../twin.py):

```python
curvature = path.curvature[path.nearest_index(state)]
yaw = state.yaw - self.params.slip(curvature, state.v)             # Eq. (6)
accel, steer = self.controller(replace(state, yaw=yaw), path)
```

Raising gains can also reduce drift, but that route is dangerous: the LQR with the smallest lateral error in Chapter 02 left the road on all four runs at the first downtown curve (diagnosed in [Section 5 of LQR](../04_lqr/README.en.md#5-why-things-changed)).

Two interface values passed into the original code also had to be adjusted:

- **Steering angle**: Pass the vehicle's actual turning angle $\arctan(Lr/v)$ (where $r$ is yaw rate) as `state.steer` instead of raw wheel angle, because here the body lags rather than the wheel.
- **MPC constraint**: Chapter 02's MPC computed per-step steering limits from actuator lag; here wheel slew rate sets the limit, so we passed that value instead.

Once compensated, all five controllers are solid—their remaining differences are far smaller than [sensor noise](../../04_estimation/02_ekf_ukf/README.en.md).

## 6. Limitations

- **Exact state assumed**: Simulator ground truth was used.
- **No tire saturation**: CARLA's default tires are [far grippier than real ones](../../00_vehicle_measurement/README.en.md#63-limits-and-pedals).
- **Known $c$**: Eq. (6) relies on the measured cornering stiffness, which varies with tires and road surface on real vehicles.
- **Single run per condition**: Without noise, repeats are nearly identical, so small ranking gaps should not be over-interpreted.

## References

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>Compares controllers in a simulator with tires and also observes kinematic controllers drifting outward as speed increases.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>Tests a kinematic-model MPC on a real vehicle.
