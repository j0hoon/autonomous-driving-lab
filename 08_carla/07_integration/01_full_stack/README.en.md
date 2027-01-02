<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Full-Stack Integrated Driving: CARLA Experiments

> **One-line summary**: Dropping Chapter 07's stack unmodified into downtown CARLA sends the car out of its lane in all 8 runs. Adapting it to this vehicle yields zero collisions and zero lane departures in all 8 runs, cutting lateral error from 1.12 m to 0.18 m.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · GPS (Global Positioning System) · RMS (Root Mean Square) · LQR (Linear Quadratic Regulator)
>
> **Original document**: [Full-Stack Integrated Driving](../../../07_integration/01_full_stack/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/07_integration/01_full_stack/run.py --ports 2000` (~15 min for model and ~35 min for CARLA on 32 cores). Use `--replot` without a server

![CARLA view](results/carla.gif)

Downtown Town10HD. The ego car yields to a pedestrian in a crosswalk, yields to a car cutting in from an intersection, and stops behind it when that car brakes hard. Shown at 3× speed. Recorded with [film_stack.py](film_stack.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| The full stack avoids collisions | Collisions 0/100, lane departures 5/100 | Tires slip, pedals lag, and LiDAR sees only one face of other cars |
| Prediction prevents the most collisions | Removing it gives 33/100 collisions | A car entering from an intersection turns along a curve, harder to predict |
| Safety filter provides clearance margin | Removing it shrinks min gap 2.06 m → 1.13 m | Brakes respond with ~0.1 s lag |

We add one more question: earlier documents in Chapter 08 built one compensation for each of these differences. **Are all of those compensations still needed once everything is wired together?**

![Stack and CARLA](../../../assets/figures/carla_full_stack.svg)

## 2. Test Conditions

- **Location**: 310 m downtown route in Town10HD passing sequentially through a crosswalk, a ~40 m radius curve, and an intersection
- **Pedestrian**: Crosses the crosswalk at 1.2–1.8 m/s
- **Other car**: Turns left out of the cross street into the ego lane, then brakes hard shortly after
- **Seeds**: Vary pedestrian/car timing, speeds, and sensor noise. 100 seeds for the model; the first 8 of those for CARLA
- **Sensors**: Position, yaw rate, and LiDAR points come from CARLA's GPS, gyro, and LiDAR with the same noise magnitudes as Chapter 07; speed and steering angle add noise to simulator values
- **Lane departure**: Counted whenever lateral error exceeds 0.80 m (3.5 m lane width, 1.9 m vehicle width)
- **Difference from the original**: Uses real map lanes, and the other car enters from an intersection rather than an adjacent lane. Rather than comparing raw numbers to Chapter 07, we compare ablated configurations on the exact same scene

The **full stack** adds every compensation below to Chapter 07's components; we ablate them one by one:

| Configuration | What is removed | Document that introduced it |
| --- | --- | --- |
| No slip compensation | Accounting for curve slip angle in localization and steering | [Controller Comparison](../../02_control/06_comparison/README.en.md), [Localization](../../04_estimation/02_ekf_ukf/README.en.md) |
| No speed feedback | Correcting the gap between planned and actual speed | [Speed Planning](../../03_planning/07_speed_planning/README.en.md) |
| No box fitting | Fitting a car-shaped box to LiDAR points | [Tracking](../../06_prediction/01_imm/README.en.md) |
| Replan every 0.5 s | Replanning every 0.2 s | This document |
| Ch. 07 as-is | All of the above, plus measured vehicle parameters, gyro, updated speed planner, and safety-filter braking margin | |
| No prediction, No safety filter | Modules also ablated in Chapter 07 | |

## 3. Predictions

Computed over 100 seeds per configuration with the [calibrated model](loop.py), never tuned against CARLA outcomes—though the model itself comes from earlier CARLA measurements, and reducing trust in the gyro (variance inflation factor 0.02) was added due to an issue seen in an earlier CARLA iteration.

> **Predictions**
> 1. The full stack has 0/100 collisions and almost no lane departures (1/100).
> 2. Ch. 07 as-is leaves the lane every time (100/100), without colliding.
> 3. Removing prediction causes collisions in more than two-thirds of runs (76/100).
> 4. Removing the safety filter still causes no collisions, but cuts minimum clearance to the other car from 2.33 m to 1.03 m.
> 5. Removing slip compensation, speed feedback, box fitting, or faster replanning individually does not increase collisions or departures.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Ablating One Component at a Time

![Ablation](results/ablation.png)

Gray: 100 model runs; blue: 8 CARLA runs. Lateral error and clearance are medians.

| Configuration | Collisions, model | Collisions, CARLA | Departures, model | Departures, CARLA | Lateral RMS, model [m] | CARLA [m] | Min gap to car, CARLA [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Full stack** | 0/100 | **0/8** | 1/100 | **0/8** | 0.17 | 0.18 | 3.32 |
| Ch. 07 as-is | 0/100 | 1/8 | 100/100 | **8/8** | 0.55 | 1.12 | 4.05 |
| No slip compensation | 0/100 | 0/8 | 1/100 | 0/8 | 0.19 | 0.22 | 3.30 |
| No speed feedback | 0/100 | 0/8 | 1/100 | 0/8 | 0.17 | 0.27 | 1.95 |
| No box fitting | 0/100 | 0/8 | 1/100 | 0/8 | 0.17 | 0.22 | 4.10 |
| Replan every 0.5 s | 0/100 | 0/8 | 1/100 | 0/8 | 0.17 | 0.21 | 2.27 |
| No prediction | 76/100 | **4/8** | 1/100 | 0/8 | 0.19 | 0.16 | 0.44 |
| No safety filter | 0/100 | 0/8 | 1/100 | 1/8 | 0.17 | 0.25 | 1.64 |

- **Prediction 1 holds.** The full stack completed all 8 runs collision-free and inside its lane.
- **Prediction 2 holds in direction only.** Ch. 07 as-is departs the lane in all 8 runs, yet the deviation is twice the model's and one run collides (examined in Section 5).
- **Prediction 3 holds.** Removing prediction causes half of CARLA runs to collide (3/8 in the model on the same 8 seeds). Prediction remains the primary collision preventer here too.
- **Prediction 4 holds.** Removing the safety filter produces zero collisions but halves clearance—the same conclusion as Chapter 07.

### 4.2 Are All Compensations Really Needed?

Paired by seed, showing the increase in lateral RMS (mean and 95% confidence interval):

| Removed | Model [cm] | CARLA [cm] | Model, GPS noise 0.05 m [cm] |
| --- | ---: | ---: | ---: |
| Slip compensation | +1.9 ± 0.5 | +5.7 ± 5.7 | +1.0 ± 0.1 |
| Speed feedback | 0.0 ± 0.0 | +6.1 ± 5.3 | - |
| Box fitting | 0.0 ± 0.0 | +4.3 ± 5.0 | 0.0 ± 0.0 |
| 0.2 s replanning | 0.0 ± 0.1 | +4.9 ± 6.8 | - |
| Safety filter | 0.0 ± 0.0 | +7.4 ± 6.6 | - |

**Only slip compensation shows a clear effect**, and only in the model. Most lateral error comes from GPS noise (0.5 m std dev), burying ~2 cm inside it. When GPS noise drops to 0.05 m, total lateral error falls to 3.6 cm, and the 1.0 cm from slip compensation is no longer negligible.

Read the CARLA column with caution: safety filter and box fitting have nothing to do with steering, yet appear to worsen lateral RMS by 4–7 cm. All five ablations shifting the same way likely reflects a lucky baseline draw on the 8 full-stack runs; 8 runs cannot resolve it.

### 4.3 A Single Run

![Single run](results/story.png)

In the top panel, staying clear of the orange and red curves means no collision. The ego car slows to 2 m/s for the pedestrian, follows the merging car from the intersection, and stops when that car stops. Red bands mark where the safety filter brakes harder than planned.

![Animated example](results/animation.gif)

Top-down view of the same scene. The bottom strip removes prediction only and strikes the pedestrian.

## 5. Why It Changed

**Chapter 07's stack does not know this car.** To isolate what causes lane departures, we fixed one piece at a time starting from Ch. 07 as-is:

| Configuration | Departures, model | Departures, CARLA | Lateral RMS, model [m] | CARLA [m] | Steering-rate RMS, CARLA [deg/s] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Ch. 07 as-is | 100/100 | 8/8 | 0.55 | 1.12 | 96 |
| Fix steering gain only | 100/100 | 8/8 | 0.48 | 0.62 | 19 |
| Fix localization only | 1/100 | 1/8 | 0.19 | 0.30 | 33 |
| Full stack | 1/100 | 0/8 | 0.17 | 0.18 | 13 |

Two separate mechanisms are at work:

1. **Lane departures come from localization.** Ch. 07's filter computes yaw rate from steering angle assuming a 2.7 m wheelbase. Because the real wheelbase is 3.005 m, it overestimates turning by 11% on every curve. The updated filter measures yaw rate directly with the gyro; fixing this alone nearly eliminates departures.
2. **The extra error beyond the model comes from steering gains.** Ch. 07's LQR was tuned assuming a 0.2 s steering lag. On this faster car, it amplifies steering-sensor noise into nonstop wheel chatter. Fixing the gains drops CARLA lateral RMS from 1.12 m to 0.62 m, close to the model's 0.48 m. Why chatter hurts CARLA more than the model was not investigated.

## 6. Limitations

- **Only 8 runs in CARLA**: Even with 0/8 collisions, the true collision rate could still exceed 30%. Claims about rare events rely on the 100 model runs.
- **Scripted other agents**: The pedestrian and other car follow fixed paths without physics so the model and CARLA face identical scenarios; they do not react to the ego car.
- **Known point ownership**: Semantic LiDAR provides object IDs; point-cloud clustering is out of scope.
- **No lane or signal perception**: Lanes come from the map and all traffic lights are forced green.

## References

1. C. Urmson et al., [Autonomous Driving in Urban Environments: Boss and the Urban Challenge](https://doi.org/10.1002/rob.20255), Journal of Field Robotics, 2008<br>Documents in detail how modules that worked well in isolation failed once integrated together.
