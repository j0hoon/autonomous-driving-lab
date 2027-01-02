<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IDM and MOBIL: CARLA Experiments

> **One-line summary**: Even in a platoon of CARLA vehicles, waves amplify exactly as the original formula predicts. At 10 m/s, relaxed drivers ($a = 0.6$) amplify a 45 s wave by 1.046× per car (predicted 1.044×), and a phantom traffic jam forms on a 12-car roundabout. A 0.1 s pedal lag barely shifts this stability boundary; instead, a pedal lookup table off by up to 0.19 m/s² hid the jam completely. Altruistic drivers who weigh others' cost equally with their own ($p = 1$) still make the whole road fastest (from 7.48 to 9.84 m/s).
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · IDM (Intelligent Driver Model) · MOBIL (Minimizing Overall Braking Induced by Lane changes)
>
> **Original document**: [IDM and MOBIL](../../../06_prediction/02_idm_mobil/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/06_prediction/02_idm_mobil/run.py --port 2000` (~1 h 30 min). Individual parts can be run with flags such as `--part lanes_p1_0`. Use `--replot` without a server (~2 min)

![CARLA view](results/carla.gif)

The same 12 cars circling the same roundabout (Town03), sped up 20×. Left: relaxed drivers ($a = 0.6$) develop a phantom traffic jam; right: agile drivers ($a = 2.5$) flow smoothly. Recorded with [film_ring.py](film_ring.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| Only slow waves survive and amplify | 1.043× per car at 10 m/s, 45 s period | Original model has zero lag; CARLA pedals lag by 0.107–0.147 s |
| More agile drivers are more stable | Stable above $a = 1.35$ m/s² at 10 m/s | Lag may require higher agility |
| Phantom traffic jams emerge spontaneously | Uniform 4.43 m/s vs. actual mean 2.58 m/s | Curved road and imperfect pedal tracking |
| Courteous lane changes speed up everyone | 17.89 to 22.20 m/s | Real lane changes take time and occupy two lanes simultaneously |

## 2. Test Conditions

- **Drivers**: Uses the [original IDM](../../../06_prediction/02_idm_mobil/idm.py) and [MOBIL](../../../06_prediction/02_idm_mobil/mobil.py) directly, without CARLA's Traffic Manager
- **Vehicles**: All Tesla Model 3 (length 4.79 m) driven by CARLA physics. Desired IDM acceleration is mapped to pedals via a measured pedal table, and steering follows the lane via [Pure Pursuit](../../../02_control/02_pure_pursuit/README.en.md)
- **Pedal-table calibration**: Steady-state acceleration offset required to hold constant speed is pre-measured every 0.5 m/s and added as compensation (compared against uncalibrated runs in Section 4.3). Gravity on slopes is also compensated on the highway

| Experiment | Road | Vehicles | Setup |
| --- | --- | --- | --- |
| Gain | Closed loop in city (Town10HD) for 5, 10 m/s; highway (Town04) for 15 m/s | 1 leader + 4 followers, four platoons | Leader oscillates at five periods simultaneously with 0.25 m/s amplitude; $a \in \{0.6, 1, 1.4, 1.8\}$ |
| Single brake pulse | City, 10 m/s | 1 leader + 30 followers, $a = 0.6$ | Leader slows by 1 m/s once then recovers |
| Phantom jam | Roundabout (Town03), 147 m circumference | 12 cars | Perturb one car forward by 1 m, run 400 s |
| Lane changes | Two-lane city loop, 761 m circumference | 36 cars (9 targeting 7.5 m/s, rest 12.5 m/s) | $a = 1.5$, 200 s (excluding first 60 s), 4 initial placements |

**Subtracting road geometry effects.** On curved lanes, the platoon ripples slightly even when the leader holds constant speed. We therefore run an extra baseline drive with a steady leader and subtract its oscillation in both amplitude and phase. Lane-changing cars take 3.5 s to cross and are counted as occupying both lanes throughout the transition.

We initially planned 24 cars for the lane-change test as in the original experiment, but pre-checking with the analytic model showed politeness had no visible effect at that density and speed, so we increased to 36 cars **before** running CARLA.

## 3. Predictions

Re-solving [original Eq. (4)](../../../06_prediction/02_idm_mobil/README.en.md) for a vehicle that tracks requested acceleration with delay $D$ gives the per-vehicle transfer function (same symbols as the original):

$$
G(\omega) = \frac{f_s - i\omega f_\Delta}{f_s - \omega^2 - iD\omega^3 - i\omega(f_v + f_\Delta)} \qquad (1)
$$

Delay enters only through $\omega^3$. For slow oscillations ($\omega \to 0$), delay vanishes first—so the long-wavelength stability boundary (original Eq. (7)) is unchanged even for a 1 s delay! Delay only slightly amplifies short-period waves.

> **Predictions**
> 1. A 0.107 s delay shifts the 45 s wave gain only from 1.042 to 1.044; at 10 s period it grows from 0.629 to 0.657, still well below 1.
> 2. The critical $a$ where 45 s waves die out is 1.40, 1.30, and 1.01 m/s² at 5, 10, and 15 m/s—just 0.02–0.05 higher than without delay.
> 3. Twelve cars with $a = 0.6$ form a roundabout jam, dropping mean speed from 4.54 to 2.56 m/s; no jam forms at $a = 2.5$.
> 4. In lane changes, $p = 1$ maximizes overall speed, $p = 0.2$ matches $p = 0$, and relaxing the safety threshold to 9 only increases lane-change count.

Predictions 1–2 come from Eq. (1); Predictions 3–4 come from a delayed vehicle model ([model.py](model.py)) paired with the original MOBIL.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Per-Vehicle Amplification Factor

![Gain and boundary](results/waves.png)

At 10 m/s, $a = 0.6$. Per-car gain extracted across four followers:

| Wave period [s] | Original experiment | No delay | Prediction, Eq. (1) | CARLA raw | CARLA, road effect subtracted |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 0.636 | 0.629 | 0.657 | 0.675 | 0.642 |
| 20 | 0.946 | 0.942 | 0.960 | 0.828 | 0.952 |
| 30 | 1.031 | 1.029 | 1.037 | 1.036 | 1.032 |
| 45 | 1.043 | 1.042 | 1.044 | 1.045 | **1.046** |
| 90 | 1.019 | 1.018 | 1.019 | 1.010 | 1.012 |

**Prediction 1 holds for slow waves.** Above 20 s period, CARLA agrees with Eq. (1) within 0.008. Because the delay contribution is even smaller, this measurement cannot distinguish the delayed and undelayed formulas. Without subtracting road effects, the 20 s period reads 0.828 because lane corners recur nearly every 20 s and create road-induced ripples.

Speed drop [m/s] along the platoon when the leader briefly brakes by 1 m/s:

| Follower # | Original experiment | Prediction: model | CARLA raw | Steady-leader baseline | Difference |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 1.00 | 1.01 | 1.02 | 0.05 | 0.99 |
| 10 | 1.11 | 1.16 | 1.34 | 0.24 | 1.12 |
| 20 | 1.31 | 1.41 | 1.82 | 0.31 | 1.53 |
| 30 | - | 1.73 | 2.45 | 0.35 | 2.20 |

A 1 m/s dip at the front grows to 2.45 m/s by the 30th car—2.20 m/s even after subtracting road ripples, above the model's 1.73 m/s. Over 30 cars, even a 0.01 per-car difference compounds to 1.3×, though its source was not investigated.

### 4.2 How Agile Must Drivers Be?

| Speed [m/s] | Period [s] | No delay [m/s²] | Prediction, Eq. (1) | If delay = 1 s | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 45 | 1.38 | 1.40 | 1.52 | 1.21 |
| 5 | 90 | 1.43 | 1.44 | 1.47 | 1.13 |
| 10 | 45 | 1.27 | 1.30 | 1.51 | **1.31** |
| 10 | 90 | 1.37 | 1.38 | 1.43 | 0.99 |
| 15 | 45 | 0.96 | 1.01 | 1.30 | **0.99** |
| 15 | 90 | 1.14 | 1.15 | 1.22 | 1.33 |

**Prediction 2 holds at 45 s period for 10 and 15 m/s, and is off by 0.2–0.4 elsewhere.** The 90 s period is hard to pin down this way: gain varies so flatly (1.005 at $a = 1$ to 1.000 at $a = 1.4$) that a 0.005 measurement error moves the threshold by 0.4 m/s².

At 5 m/s, both periods are **more stable** than predicted (even 20 s gain is 1.003 rather than 1.054). Residual speed-dependent pedal-table error may act as mild damping (unverified).

### 4.3 Phantom Traffic Jam

![Roundabout](results/ring.png)

| Case | Uniform flow [m/s] | Pred: mean [m/s] | CARLA: mean [m/s] | Last 100 s speed range, CARLA [m/s] | Jam propagation speed, pred / CARLA [m/s] |
| --- | ---: | ---: | ---: | ---: | ---: |
| $a = 0.6$ | 4.54 | 2.56 | **3.30** | 0.00–6.12 | -2.9 / -3.6 |
| $a = 2.5$ | 4.54 | 4.54 | 4.53 | 4.53–4.54 | - |
| $a = 0.6$, uncalibrated pedal table | 4.54 | 3.69 | 3.65 | 3.64–3.65 | - |

**Prediction 3 correctly predicts the jam, though overestimating its severity.** Nudging one car by just 1 m causes full stops within 150 s, with the jam propagating backward against traffic and cutting mean speed by 27% (why milder than the model's 44% was not investigated).

**Initially, no jam formed at all.** On the first uncalibrated run, all 12 cars circled smoothly at 3.65 m/s. Measuring steady-speed acceleration revealed the pedal table fell short by 0.190 m/s² at 4 m/s. Because this shortfall grows with speed from 2 to 4 m/s, it acted like artificial drag—slowing fast cars and pushing slow cars. We confirmed both ways: calibrating the table restores the jam in CARLA, while adding the same shortfall into the analytic model erases the jam and yields uniform 3.69 m/s flow.

### 4.4 Lane Changes

Averages over 4 placements in CARLA and 20 in the model; $\pm$ denotes standard error of the mean.

| Rule | Orig: speed [m/s] / count | Pred: speed [m/s] | CARLA [m/s] | Pred: count | CARLA | Max follower decel, CARLA [m/s²] | Min gap, CARLA [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| No lane changes | 17.89 / 0 | 7.46 ± 0.00 | 7.48 ± 0.01 | 0 | 0 | - | 9.19 |
| $p = 0$ | 19.56 / 98 | 7.94 ± 0.18 | 8.33 ± 0.32 | 110 | 101 | 2.99 | 8.49 |
| $p = 0.2$ | 19.53 / 62 | 8.09 ± 0.21 | 8.47 ± 0.45 | 92 | 140 | 3.00 | 8.17 |
| $p = 1$ | 22.20 / 80 | 9.82 ± 0.15 | **9.84 ± 0.02** | 113 | 95 | 1.89 | 8.97 |
| $p = 0$, safety limit 9 | 20.22 / 201 | 7.97 ± 0.19 | 8.45 ± 0.48 | 202 | 176 | 8.99 | 7.39 |

**Prediction 4 holds for speed.** Just as in the original experiment, only $p = 1$ stands out clearly.

- **Politeness speeds everyone up.** $p = 1$ is 32% faster than no lane changes and 18% faster than $p = 0$, while imposing the gentlest max follower braking (1.89 m/s²).
- **A little politeness does nothing.** $p = 0.2$ is within error bars of $p = 0$ in speed. Count rose to 140 instead of falling to 92 because one placement had 340 changes; the other three all had fewer than $p = 0$.
- **Safety bounds are respected.** Computed follower deceleration at lane-change initiation never exceeds 3 or 9 m/s². Relaxing to 9 raises count without improving speed beyond error bars, with zero collisions.

**Outcomes bifurcate rather than clustering in the middle.** Most placements either stay bottled up behind slow cars at 7.5–8.4 m/s or break free near 10 m/s. In the model, placements exceeding 9.5 m/s occur in 2/20 runs for $p = 0$ versus 18/20 for $p = 1$ (0/4 vs. 4/4 in CARLA). Thus $p = 1$'s gain is not every car going slightly faster, but **far more configurations unlocking**. What spatial arrangement of slow cars traps traffic was not determined (final counts of slow cars per lane did not separate the two regimes).

We also tested the effect of occupying both lanes during the 3.5 s maneuver: counting the car only in its target lane (as in the original) keeps $p = 0$ speed identical at 8.34 m/s while changing count from 101 to 118 and minimum gap from 8.49 to 6.83 m.

## 5. Why It Changed

- **Delay matters little.** In Eq. (1), delay enters only via $\omega^3$ and vanishes for slow waves; measured 10 m/s gains sit too close to separate delayed and undelayed equations.
- **A tiny pedal-table error flipped the qualitative result.** 0.19 m/s² is barely noticeable when driving one car, yet platoon stability hinges on a few percent per car. Seeing no jam in a simulator does not prove the driver model is stable.
- **The road itself injects ripples.** Even with a constant-speed leader, the 30th car swings by 0.35 m/s; isolating leader-induced waves requires subtracting a steady-leader baseline.
- **Finite lane-change duration did not change average speed.** Whether or not lane-changing cars block both lanes, $p = 0$ mean speed is unchanged.

## 6. Limitations

- **Homogeneous vehicles**: Mixing in high-lag vehicles like trucks could destabilize short-period waves too.
- **Single run per gain/jam condition**: Run-to-run variability was not measured.
- **Exact neighbor states**: Using real sensors adds [tracking](../01_imm/README.en.md) noise and latency.
- **Only four lane-change placements in CARLA**: Because outcomes bifurcate, averages for $p = 0$, $0.2$, and safety limit 9 swing heavily with a single placement.
- **Two lanes and no traffic lights for MOBIL**: Uses city streets, but without signals or cross traffic.
