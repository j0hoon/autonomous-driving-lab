<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IMM: CARLA Experiments

> **One-line summary**: In CARLA too, IMM detects a turning car mid-turn in 0.2–1.5 s and predicts a continuously turning car 3 s ahead within 1.8 m, while still missing a lane-changing car by 10 m. What changes is the sensor: LiDAR sees only the facing surface of a vehicle rather than its center, biasing the point centroid by nearly 2 m. Fitting a known-size box using **an orientation estimated from the point shape itself** brings the bias down to a few centimeters.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · IMM (Interacting Multiple Model) · LiDAR (Light Detection and Ranging) · RMS (Root Mean Square) · NEES (Normalized Estimation Error Squared)
>
> **Original document**: [IMM](../../../06_prediction/01_imm/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/06_prediction/01_imm/run.py --port 2000` (~5 min). Use `--replot` without a server (~1 min)

![CARLA view](results/carla.gif)

View from the ego car waiting at an intersection, tracking a car emerging from the left road and making a left turn with LiDAR. Blue box: tracked pose; orange curve: 2 s prediction. Recorded with [film_tracking.py](film_tracking.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| IMM is consistent on both straight and turning segments | NEES 1.9 and 2.6 (nominal 4) | Chapter 06 assumed measuring the vehicle **center** with 0.4 m noise; no such sensor exists |
| Detects a turn within 1 s | 0.79 s (formula 0.75 s) | Real vehicles ramp into turns gradually, and yaw rates differ from the model's 0.4 rad/s |
| Predicts a continuously turning car up to 3 s ahead | 2.47 m at 3 s | Entering a roundabout involves a brief counter-steer first |
| Fails to predict a lane-changing car | 11.12 m at 3 s | A better sensor might improve it |

## 2. Test Conditions

- **Sensor**: 64-beam LiDAR at 1.9 m roof height, every 0.1 s
- **Target vehicle**: Tesla Model 3 (length 4.79 m, width 1.90 m) driven by CARLA physics. CARLA's reported width of 2.16 m includes side mirrors, so we use the main body width hit by the laser
- **Tracker**: Original Chapter 06 IMM unchanged (straight + $\pm 0.4$ rad/s turn models). Unmodeled acceleration noise is set to 2 m/s² because turning at 0.2 rad/s at 10 m/s differs from the nearest model by $0.2 \times 10 = 2$ m/s²

| Scene | Road | Ego car | Target car |
| --- | --- | --- | --- |
| Left turn | Downtown intersection (Town10HD) | Waiting at stop line | Emerges from left road at 5, 7, 9 m/s, turns left, drives away |
| Roundabout | 147 m circumference (Town03) | Following 16 m behind | Enters from south and north approaches at 7, 8.5 m/s and keeps circling |
| Lane change | Highway (Town04) | Following 20 m behind at 10 m/s | Moves into the left lane |

Four position inputs to the filter are compared (first three use 0.1 m measurement noise):

| Input position | Description |
| --- | --- |
| Point centroid | Raw average of LiDAR points, no correction |
| Box, tracked heading | Box oriented along the tracker's estimated **velocity heading** |
| Box, shape heading | Box oriented along the heading estimated from **point-cloud shape** |
| Ground truth + 0.4 m noise | Chapter 06's sensor, for reference |

## 3. Predictions

![Point centroid vs. true center](../../../assets/figures/carla_tracking.svg)

**Where does the point centroid lie?** Points fall only on faces visible to the sensor. Viewed from directly behind, all points land on the rear bumper, shifting the centroid from the center of a car of length $2a$ by

$$
b = -a = -2.4 \text{ m} \qquad (1)
$$

Because this bias points the same way every scan, temporal filtering cannot average it away.

**Recovering the center from visible faces.** Rotate points into the target vehicle's frame and examine each axis separately. With point bounds $l, u$, sensor at 0, and half-size $a$, the axis center is

$$
m = \begin{cases} l + a & l > 0 \\
u - a & u < 0 \\
(l + u)/2 & \text{otherwise} \end{cases} \qquad (2)
$$

The first case means the near face is at $l$; the third applies when the sensor lies within the vehicle's span along that axis so both ends are visible. To reject stray points, $l$ and $u$ use the 2nd and 98th percentiles.

**Wrong heading shifts the center.** The simplest orientation source is the tracker's previous estimated velocity heading. If that heading is off by $\varepsilon$, projecting from the rear bumper to the center misses by

$$
\Delta \approx a\varepsilon \qquad (3)
$$

A 5° error causes a 21 cm shift. That biased position feeds into velocity estimation, which sets the next box's heading—a **closed feedback loop where the tracker eats its own output**, risking sustained lateral oscillation.

**Estimating heading directly from the points.** From above, a car is a rectangle. Rotate the points by angle $\phi$ and pick the angle where points hug the rectangle edges most tightly. Letting $d_i(\phi)$ be point $i$'s distance to the nearest edge:

$$
\phi^\ast = \arg\max_\phi \sum_i \frac{1}{\max(d_i(\phi), d_0)} \qquad (4)
$$

Here $d_0 = 0.1$ m prevents a single ultra-close point from dominating. We sweep 0° to 89° in 1° steps, pick whichever of the four 90°-equivalent headings is closest to the previous estimate, and blend 50/50. No tracker output enters this heading. In [detector.py](detector.py), `fit_box` implements Eq. (2) and `heading_of` implements Eq. (4).

> **Predictions**
> 1. Following from behind, the point centroid lags 2.4 m behind the center per Eq. (1).
> 2. This bias survives unchanged through IMM.
> 3. Estimating box orientation via Eq. (4) yields more accurate velocity than using tracked heading.
> 4. Turn-detection latency via [original Eq. (6)](../../../06_prediction/01_imm/README.en.md) is 0.70–1.13 s for Ch. 06's sensor and 0.45–0.72 s for the LiDAR box.
> 5. IMM predicts continuously turning cars out to 3 s, while still failing on lane changes even with a better sensor.

Eq. (4) was added after observing oscillation with tracked heading in an initial version of this experiment. Prediction 3 was verified first on flat-ground point recordings before running the city scenes.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Sensor-Induced Bias

![Bias](results/bias.png)

Results using the target vehicle's true heading:

| Scene | Method | Longitudinal bias range [m] | Error RMS [m] |
| --- | --- | --- | ---: |
| Left turn | Point centroid | -2.18 to 1.75 | 1.43 |
| Left turn | Box fitting | -0.32 to 0.08 | 0.08 |
| Lane change | Point centroid | -2.05 to -1.71 | 1.92 |
| Lane change | Box fitting | 0.03 to 0.04 | 0.04 |

**Prediction 1 gets the sign right but overestimates the magnitude.** Measured bias averages 1.91 m, likely because the roof-mounted LiDAR also hits the rear window and roof in addition to the rear bumper (not verified separately). On a left-turning car, bias **migrates by nearly 4 m** from front to rear as the visible face switches from the front to the back.

### 4.2 Tracking with a Single Filter

![Tracking](results/tracking.png)

Excluding the first 1.5 s; left turn is at 7 m/s.

| Scene | Input position | Position RMS [m] | Velocity RMS [m/s] | Heading RMS [deg] | NEES (nominal 4) |
| --- | --- | ---: | ---: | ---: | ---: |
| Left turn | Point centroid | 1.46 | 0.48 | - | 772.4 |
| Left turn | Box, tracked heading | 0.12 | 0.47 | 3.6 | 4.0 |
| Left turn | **Box, shape heading** | **0.08** | **0.27** | 1.6 | 2.2 |
| Left turn | Truth + 0.4 m noise | 0.29 | 0.68 | - | 2.5 |
| Lane change | Point centroid | 1.90 | 0.36 | - | 1345.1 |
| Lane change | Box, tracked heading | 0.06 | 0.31 | 1.7 | 1.1 |
| Lane change | **Box, shape heading** | **0.05** | **0.26** | 0.7 | 0.8 |
| Lane change | Truth + 0.4 m noise | 0.30 | 0.79 | - | 2.8 |

- **Prediction 2 holds.** Point centroids stay 1.5–1.9 m off even after IMM; NEES in the hundreds means the filter has no idea it is biased. Velocity error is only 0.4–0.5 m/s because a constant offset cancels when differentiating positions.
- **Prediction 3 holds.** Using tracked heading lets velocity error spike up to 1.7 m/s around 9–10 s as the left turn finishes.
- **With the same sensor, Ch. 06's filter stays consistent.** Truth + 0.4 m noise gives NEES 2.5 and 2.8, matching the original experiment.

### 4.3 How Fast Does It Detect a Turn?

![Detection time](results/turns.png)

Time [s] from when yaw rate reaches half its steady value until the left-turn model has the highest probability. Ch. 06 sensor values are mean ± std over 40 noise draws.

| Scene | Yaw rate [rad/s] | Ch. 06 sensor, pred | Ch. 06 sensor | LiDAR box, pred | LiDAR box | Angle turned by detection [deg] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Original experiment | 0.40 | 0.75 | 0.79 ± 0.11 | - | - | - |
| Intersection, 5 m/s | 0.27 | 1.13 | 0.95 ± 0.47 | 0.72 | 1.50 | 23 |
| Intersection, 7 m/s | 0.38 | 0.86 | 0.67 ± 0.21 | 0.55 | 0.60 | 15 |
| Intersection, 9 m/s | 0.49 | 0.70 | 0.60 ± 0.13 | 0.45 | 0.50 | 15 |
| Roundabout, south, 7 m/s | 0.31 | 0.94 | 0.50 ± 0.42 | 0.60 | 0.50 | 10 |
| Roundabout, south, 8.5 m/s | 0.37 | 0.80 | 0.45 ± 0.23 | 0.51 | 0.20 | 6 |
| Roundabout, north, 7 m/s | 0.31 | 0.94 | 0.61 ± 0.39 | 0.60 | 0.60 | 12 |
| Roundabout, north, 8.5 m/s | 0.37 | 0.80 | 0.12 ± 0.82 | 0.51 | 0.30 | 6 |

**Prediction 4 is close only for the 7 and 9 m/s intersections.** Even knowing position to 5–6 cm, the LiDAR box does not detect turns much faster than 0.5 s—consistent with noise entering Eq. (6) only to the 1/5 power.

- **At 5 m/s, LiDAR took 1.50 s—twice the prediction.** A 0.27 rad/s yaw rate sits near the midpoint between straight (0) and turning (0.4), and only crosses 0.2 after 0.3 s. That still leaves 0.5 s unexplained (cause not verified).
- **Roundabout entries are mostly faster than predicted.** Eq. (6) assumes prior straight motion, whereas entering cars first veer right before turning left—as the right plot shows, the right-turn model was winning just beforehand.

### 4.4 How Far Ahead Can It Predict?

Mean prediction error [m] at 1, 2, and 3 s ahead. Roundabout predictions span 1.5–4.5 s after turn start across all four runs; lane-change predictions cover the initial steering maneuver as in the original experiment.

| Scene | Filter | Original experiment | Ch. 06 sensor, CARLA | LiDAR box, CARLA |
| --- | --- | ---: | ---: | ---: |
| Continuously turning | Straight model, low noise | 11.79 / 22.75 / 36.32 | 7.65 / 15.01 / 24.25 | 4.09 / 9.81 / 17.68 |
| Continuously turning | Straight model, high noise | 3.94 / 11.29 / 22.02 | 2.63 / 7.41 / 14.46 | 1.75 / 5.96 / 12.49 |
| Continuously turning | **IMM** | 0.52 / 1.31 / 2.47 | 0.84 / 2.05 / 3.94 | **0.24 / 0.78 / 1.77** |
| Lane change | Straight model, low noise | 2.28 / 2.38 / 2.13 | 2.26 / 2.30 / 2.06 | **1.43 / 1.24 / 1.27** |
| Lane change | Straight model, high noise | 1.16 / 1.79 / 2.74 | 1.25 / 1.91 / 2.86 | 0.64 / 1.73 / 3.47 |
| Lane change | IMM | 2.11 / 5.73 / 11.12 | 2.19 / 5.75 / 11.03 | 1.17 / 4.89 / 10.26 |

**Prediction 5 holds.** With Ch. 06's sensor, lane-change errors virtually reproduce the original numbers. Even knowing position to 5 cm with the LiDAR box, IMM still misses 3 s ahead by 10 m—because what is wrong is not position, but the **assumption** that the vehicle will keep turning.

Averaged over the whole scene, the gap shrinks while the ranking stays the same (comparing from the same shape-heading track):

| Whole scene, 2 s ahead [m] | IMM prediction | Constant-velocity straight from now |
| --- | ---: | ---: |
| Left turn | **1.84** | 2.53 |
| Lane change | 1.85 | **1.28** |

Current motion alone cannot tell the two apart; knowing **where the other car intends to go** requires road geometry as well.

## 5. Why It Changed

The filter's conclusions did not change; what changed is the position fed into it.

- **Box fitting fixes the bias.** Given true heading, RMS error drops from 1.43 m to 0.08 m on the left turn and from 1.92 m to 0.04 m on the lane change.
- **Heading must come from outside the tracker.** Eq. (4) reduces velocity error from 0.47 to 0.27 m/s on the left turn and from 0.31 to 0.26 m/s on the lane change.
- **Unmodeled acceleration must be generous.** Initially we kept Ch. 06's 0.3 m/s² with tracked heading, giving 0.43 m/s velocity error, NEES 5.8, and 2.87 m 2 s prediction error on the lane change because the filter over-trusted its discrete models despite having no 0.2 rad/s mode. Raising it to 2 m/s² improves the same setup to 0.31 m/s, 1.1, and 2.16 m.

## 6. Limitations

- **Known point segmentation**: CARLA's semantic LiDAR labels which points belong to the target car; clustering points into objects is the hardest step in practice.
- **Known vehicle dimensions**: Exact length and width were supplied. Fitting a passenger-car box to a 12 m bus shifts the estimated center 3.6 m backward.
- **Ground-truth ego pose**: A 1° heading error in [localization](../../04_estimation/02_ekf_ukf/README.en.md) shifts a car 20 m ahead laterally by 35 cm.
- **Noise-free laser ranges**: No range noise, rain, or dust.
- **Single run per scene**: LiDAR box detection times are single 0.1 s-quantized samples, so small differences cannot rank scenes.
- **One lane-change profile**: Only a gentle 0.2 rad/s maneuver was tested.

## References

1. X. Zhang, W. Xu, C. Dong, J. M. Dolan, [Efficient L-Shape Fitting for Vehicle Detection Using Laser Scanners](https://doi.org/10.1109/IVS.2017.7995698), IEEE Intelligent Vehicles Symposium, 2017<br>Sweeping orientation angles to fit a rectangle; Eq. (4) is one of the criteria from this paper.
2. [CARLA Documentation: Sensors](https://carla.readthedocs.io/en/0.9.16/ref_sensors/)
