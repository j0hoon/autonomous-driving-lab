<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Speed Planning: CARLA Experiments

> **One-Line Summary**: Dilemma-zone boundaries match the formula in CARLA as well: plans just inside the boundary are respected across 10–16 m/s, while in the middle of the zone even braking at the planner's max deceleration intrudes 3.3–6.3 m into the crosswalk. However, the planner assumes requested acceleration happens instantaneously, whereas the real car lags by 0.12 s and falls a few percent short, overshooting stop lines by 0.9–5.8 m. Feedback closes that gap to within 7 cm, and safety in front of pedestrians comes from adding margins in the planner.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · QP (Quadratic Programming) · RMS (Root Mean Square)
>
> **Original Doc**: [ST Graph Speed Planning](../../../03_planning/07_speed_planning/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/07_speed_planning/run.py --port 2000` (~5 min). Use `--replot` without a server (~1 min)

![CARLA view](results/carla.gif)

A pedestrian enters a city crosswalk (Town10HD) 3.5 s later. Left: the fixed planner goes first and passes within 2 cm of the pedestrian. Right: the planner with margins yields instead. Recorded with [film_crosswalk.py](film_crosswalk.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| Higher speed widens the zone where neither yielding nor going first works | 2.6 m at 14 m/s, 7.0 m at 16 m/s | The car slows down and accelerates later than planned |
| A tiny change in arrival time flips the decision | Cost drops from 310 to 12 in 0.5 s | We can observe whether a wrong choice actually causes a collision |
| QP smoothing cuts jerk | RMS 4.00 down to 1.50 m/s³ | Vehicle lag already filters some jerk |
| Plans execute accurately (assumption of original doc) | - | Real pedals lag, and achieved force differs from requested force |

Section 6.3 of the original doc (search vs. exhaustive enumeration) is pure computation with no vehicle or map, so nothing changes in CARLA and it was not repeated.

## 2. Test Conditions

- **Planning**: [The original speed planner](../../../03_planning/07_speed_planning/speed_planner.py). Acceleration -4 to 2 m/s², 8 s horizon, 0.25 s time step
- **Stop line**: Stopping from 6–18 m/s on a straight highway lane (Town04)
- **Single pedestrian**: 35 m to a city crosswalk (Town10HD) at 10 m/s. The pedestrian crosses from the right at 1.5 m/s. Replans every 0.5 s
- **Dilemma zone**: Three pedestrians block the same crosswalk from 2 s to 5 s, with the same 10 m depth as the original experiment. No other vehicles
- **Prediction**: [A lightweight longitudinal model](../../longitudinal.py) combining the measured pedal map with the lag and loss from Section 4.1
- **Margins**: 1 m fore and aft, and 0.5 s before pedestrian entry and after exit

There are four ways to execute a plan:

| Method | Description |
| --- | --- |
| Open-loop plan | Requests only the planned acceleration; holds the brake once the plan ends |
| Replan from current speed | Replans every 0.5 s from measured position and speed, without feedback correction |
| Feedback | Adds feedback on planned position and velocity errors, Eq. (3) |
| Feedback + continuous replanning | Uses Eq. (3), and each new plan starts from **where the previous plan should be** |

All pedestrian experiments use the last method. Dilemma-zone runs follow a single initial plan to the end with feedback.

## 3. Predictions

![Lag and planning ahead of a pedestrian](../../../assets/figures/carla_speed_plan.svg)

Let planned acceleration, speed, and distance be $a_p$, $v_p$, and $s_p$.

**The lagging car.** Actual acceleration $a$ tracks the plan with lag $D$ = 0.12 s:

$$
D\dot a + a = a_p \qquad (1)
$$

**How far ahead of the plan it drifts.** Integrating Eq. (1) once gives $v - v_p = -Da$. Integrating once more gives

$$
s - s_p = D(v_0 - v) \qquad (2)
$$

At a full stop ($v = 0$), the car **overshoots the stop line by $Dv_0$**, regardless of how hard or gently it braked. Thus a truck with a 0.3 s lag overshoots by 6 m from 20 m/s no matter how smoothly it stops.

**Closing the gap.** Target the planned position and velocity with gains $k_s$ = 1 and $k_v$ = 2:

$$
a = a_p + k_s(s_p - s) + k_v(v_p - v) \qquad (3)
$$

Omitting $k_s$ and matching only velocity leaves the accumulated position error, so the car still overshoots the stop line.

> **Predictions**
> 1. Running the plan open-loop overshoots the stop line by at least $Dv_0$ (1.20 m at 10 m/s).
> 2. Adding feedback stops on the stop line at every speed.
> 3. Replanning from current speed forgets accumulated error, so higher speeds overshoot more.
> 4. Pedestrian collisions come not from vehicle lag, but because the planner checks only every 0.25 s—meaning even a zero-lag car will collide.
> 5. 10 cm inside the dilemma-zone boundary, plans are respected within 7 cm. In the middle, continuous 4 m/s² braking intrudes 3.39 m at 14 m/s and 6.32 m at 16 m/s; braking at 7 m/s² stops with over 6 m to spare.
> 6. If the pedestrian enters 0.5 s early, the no-margin planner collides while the margined planner avoids collision.
> 7. Because vehicle lag already smooths jerk, QP's gain is smaller than in the plan (3.05 to 1.33); the model predicts 2.43 to 1.35.

Prediction 4 was formulated after the first version of this experiment predicted "lag causes the collision" and proved wrong. Predictions 5–7 were computed with the model before driving in CARLA.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Plans do not execute verbatim

| Speed [m/s] | Requested Accel [m/s²] | Settled Value [m/s²] | Ratio | Lag [s] |
| ---: | ---: | ---: | ---: | ---: |
| 10 | -5 | -4.93 | 0.986 | 0.106 |
| 10 | -2 | -1.93 | 0.965 | 0.107 |
| 10 | 2 | 1.94 | 0.971 | 0.117 |
| 20 | -5 | -4.71 | 0.941 | 0.141 |
| 20 | -8 | -7.69 | 0.961 | 0.152 |

Lag is not the only issue: achieved acceleration is also 1–6% below requested. As the car decelerates, the pedal needed for a given deceleration keeps changing and the car lags behind it—though we did not verify this mechanism. Both lag and ratio from this table were fed into the model.

![Stopping](results/stopping.png)

Overshoot past the stop line [m] (negative means stopping short).

| v [m/s] | Eq. (2) | Open-Loop, Model | Open-Loop, CARLA | Replan from Speed, Model | CARLA | Feedback, CARLA | Feedback + Cont. Replan, CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 6 | 0.72 | 0.82 | 0.91 | -0.08 | -0.03 | 0.02 | 0.03 |
| 10 | 1.20 | 1.46 | 2.21 | -0.10 | -0.10 | 0.01 | 0.06 |
| 14 | 1.68 | 2.72 | 3.67 | 0.16 | 0.14 | -0.04 | 0.04 |
| 18 | 2.16 | 4.77 | 5.79 | 1.29 | 1.29 | -0.07 | 0.02 |

- **Prediction 1 holds.** Eq. (2) is a lower bound: shortfall in braking force adds up so that at 18 m/s overshoot exceeds twice the formula. Even the model underpredicted CARLA by 0.1–1.0 m.
- **Prediction 2 holds.** Eq. (3) fixes both lag and force shortfall without distinguishing them, stopping within 7 cm at every speed.
- **Prediction 3 holds from 14 m/s onward.** At 18 m/s it overshoots by 1.29 m, matching the model exactly. Starting each new plan from current speed erases the memory that the car is already behind.

The rule for a replanning car is simple: **start the new plan from where the car should be, not where it is.**

### 4.2 Dilemma zone

![Dilemma zone and smoothing](results/choices.png)

The planner's boundaries match the original experiment (22.0–24.6 m at 14 m/s; 25.0–32.0 m at 16 m/s). We drove CARLA 10 cm inside each boundary and in the middle of the zone. Intrusion is the distance entered into the blocked zone during the blocked interval (negative means remaining margin).

| Speed [m/s] | Distance [m] | Action | Ideal Car [m] | Predicted [m] | CARLA [m] | Min Pedestrian Gap, CARLA [m] |
| ---: | ---: | --- | ---: | ---: | ---: | ---: |
| 10 | 12.7 | Yield plan | -0.02 | -0.01 | -0.06 | 1.45 |
| 10 | 13.9 | Go-first plan | 0.00 | 0.06 | 0.06 | 0.25 |
| 12 | 18.2 | Yield plan | -0.02 | -0.02 | -0.07 | 1.47 |
| 12 | 17.9 | Go-first plan | 0.00 | 0.06 | 0.06 | 0.21 |
| 14 | 24.7 | Yield plan | -0.02 | -0.03 | -0.13 | 1.55 |
| 14 | 21.9 | Go-first plan | 0.00 | 0.07 | 0.07 | 0.17 |
| 14 | 23.3 | Constant 4 m/s² brake | 1.20 | 3.39 | **3.30** | 0.00 |
| 14 | 23.3 | Constant 7 m/s² brake | -7.97 | -6.27 | -6.15 | 7.50 |
| 16 | 32.1 | Yield plan | -0.02 | 0.00 | -0.13 | 1.51 |
| 16 | 24.9 | Go-first plan | 0.00 | -0.02 | 0.00 | 0.17 |
| 16 | 28.5 | Constant 4 m/s² brake | 3.48 | 6.32 | **6.32** | 0.00 |
| 16 | 28.5 | Constant 7 m/s² brake | -8.90 | -6.66 | -6.52 | 7.88 |

**Prediction 5 holds.** Only the yield plans stopped up to 13 cm earlier than predicted. Two points stand out:

- **Without feedback, the dilemma zone is deeper.** Simply requesting 4 m/s² in the middle intrudes 3.30 m instead of the 1.20 m predicted by the ideal formula.
- **This dilemma is a planner limit, not a vehicle limit.** Braking at 7 m/s² stops with over 6 m to spare. Because the zone arises from capping the planner at a comfortable 4 m/s², emergency braking can be handed off to a [safety filter](../../02_control/07_safety_filter/README.en.md).

### 4.3 Decisions flip abruptly

10 m/s, 35 m to the pedestrian, no margins.

| Pedestrian Entry Time [s] | Yield Cost | Go-First Cost | Choice |
| ---: | ---: | ---: | --- |
| 2.5 | 106 | Infeasible | Yield |
| 3 | 176 | Infeasible | Yield |
| 3.5 | 247 | 12 | Go first |
| 4 | 317 | 8 | Go first |

Just like the original experiment, cost drops from 176 to 12 between 3 s and 3.5 s. We fed the planner an entry time off by 0.5 s and drove.

| Planner | Assumed Time [s] | Actual Time [s] | Choice | Min Gap, Pred. [m] | CARLA [m] |
| --- | ---: | ---: | --- | ---: | ---: |
| No margin | 3.5 | 3.5 | Go first | 0.07 | 0.02 |
| No margin | 3.5 | 3 | Go first | Collision | **Collision** |
| With margin | 4 | 4 | Go first | 0.90 | 0.85 |
| With margin | 4 | 3.5 | Go first | 0.16 | 0.10 |
| With margin | 3.5 | 3 | Yield | 1.80 | 1.86 |

**Prediction 6 holds.** Yet a 0.5 s margin is almost completely consumed by a 0.5 s timing error, leaving only 10 cm of clearance. Time margins must be comfortably wider than the error of [prediction](../../06_prediction/01_imm/README.en.md).

### 4.4 Smoothing

Yielding to a pedestrian entering at 3 s. Computed from speeds sampled every 0.25 s.

| Plan | Original Exp.: Jerk RMS [m/s³] | Ideal Car | Predicted | CARLA | Max Accel/Decel, CARLA [m/s²] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Raw search output | 4.00 | 3.05 | 2.43 | 2.44 | 3.37 |
| QP smoothed | 1.50 | 1.33 | 1.35 | 1.38 | 2.59 |

**Prediction 7 holds.** Vehicle lag knocks off some sharp edges of the raw plan, yet QP smoothing is still 43% lower. Distance traveled is identical at 58.5 m. Because the original experiment used a different scene, raw magnitudes are not directly comparable.

### 4.5 Margins

We varied pedestrian entry time while giving the planner exact entry times. Values are minimum body-to-pedestrian gap [m].

| Entry Time [s] | Ch. 03 Planner | Fixed Planner | Fixed Planner + Margin | Choice with Margin |
| ---: | ---: | ---: | ---: | --- |
| 2 | **Collision** | 0.15 | 1.07 | Yield |
| 2.5 | **Collision** | 0.15 | 1.09 | Yield |
| 3 | **Collision** | 0.16 | 1.12 | Yield |
| 3.5 | 0.02 | 0.02 | 1.14 | Yield |
| 4 | 0.49 | 0.49 | 0.85 | Go first |
| 4.5 | 1.23 | 1.23 | 1.23 | Go first |
| 5 | 1.98 | 1.98 | 1.98 | Go first |

| Planner | Ideal Car (No Lag/Loss) Collisions | Model Collisions | CARLA Collisions |
| --- | ---: | ---: | ---: |
| Ch. 03 planner | 3 / 7 | 3 / 7 | 3 / 7 |
| Fixed planner | 0 / 7 | 0 / 7 | 0 / 7 |
| Fixed planner + margin | 0 / 7 | 0 / 7 | 0 / 7 |

**Prediction 4 holds.** Even an ideal car collides the exact same three times. The planner timed arrival for the exact moment the crosswalk cleared, leaving the pedestrian still in front of the car during the unchecked 0.23 s gap. Closing that gap eliminates collisions.

Yet not colliding is not the same as being safe. Even the fixed planner passes 2 cm from the pedestrian; adding margins keeps at least 85 cm at the closest point, which is why the 3.5 s case switches from "go first" to "yield."

![Animated example](results/animation.gif)

Top: car running the Ch. 03 planner unchanged. Bottom: car running the fixed planner with margins.

## 5. Why It Changed

**There are two separate causes.** Stop-line overshoot comes from vehicle lag and force shortfall; pedestrian collisions come from the planner. Running the exact same experiment on an ideal car with no lag or loss separated the two.

**Two fixes were made to the planner**, kept separately in [planning.py](../../planning.py) while leaving the Ch. 03 code untouched:

- **Search unable to stop.** The Ch. 03 search only considers speeds of "initial speed ± integer." Starting at 5.9 m/s, the lowest speed node is 0.9 m/s, so the car creeps into the stop zone and returns "no plan." When that happens, we solve a closed-form stop plan behind all obstacles directly
- **Gaps between check times.** When a blocked interval ends at 3.73 s, the Ch. 03 planner only checks up to 3.50 s. We pad blocked intervals outward to the enclosing grid timestamps

## 6. Limitations

- **Known pedestrian future**: In practice this comes from [tracking and prediction](../../06_prediction/01_imm/README.en.md), which can be off by meters 2 s ahead.
- **Aligned pedestrian start**: CARLA pedestrians hesitate when starting, lagging by ~0.6 m; we spawned them that much closer so entry time matched what the planner knew.
- **Forces below 10 m/s were not separately measured**: This may explain why the model underpredicted stop-line overshoot, though we did not check.
- **7 m/s² braking assumes a dry road**: On wet pavement, the car may not escape the dilemma zone.
- **One run per condition**.
