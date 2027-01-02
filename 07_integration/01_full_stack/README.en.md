<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Full-Stack Integrated Driving

> **One-line summary**: Even well-built modules fail in new ways when wired together. You need to know where errors flow.
>
> **Name**: Called full-stack integrated driving because it connects this repository's estimation, prediction, planning, and control into a single loop.
>
> **Abbreviations**: EKF (Extended Kalman Filter) · IMM (Interacting Multiple Model) · ST (Station-Time) · LQR (Linear Quadratic Regulator) · GPS (Global Positioning System) · RMS (Root Mean Square) · RSS (Responsibility-Sensitive Safety) · IDM (Intelligent Driver Model) · MOBIL (Minimizing Overall Braking Induced by Lane changes) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [EKF and UKF](../../04_estimation/02_ekf_ukf/README.en.md), [IMM](../../06_prediction/01_imm/README.en.md), [ST-Graph Speed Planning](../../03_planning/07_speed_planning/README.en.md), [LQR](../../02_control/04_lqr/README.en.md), [Safety Filter](../../02_control/07_safety_filter/README.en.md) · **Run**: From the repo root, `pip install -e .` then `python 07_integration/01_full_stack/run.py` (~4 min on 32 cores)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/full_stack/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/07_integration/01_full_stack/README.md)

![What happens in one loop](../../assets/figures/full_stack.svg)

## 1. Intuition

Previous chapters tested each module in isolation, assuming everything else was perfect. The controller knew its exact pose, and the planner knew when a pedestrian would enter the lane. In a real car, nothing is perfect: errors from upstream modules become inputs to downstream ones.

This chapter uses one scenario. The car drives along an S-shaped road where a pedestrian crosses, a car from the adjacent lane cuts in, and that car brakes suddenly. The ego car only sees noisy sensors. There are two questions: **what degrades when localization is wrong? And what breaks when you remove one module?**

![Animated example](results/animation.gif)

Same road, same noise. Top is the full stack; bottom removes prediction only. The bottom car only brakes after the pedestrian has already entered the lane.

## 2. Problem Formulation

- **Inputs**: Wheel speed and steering angle (every 0.05 s), GPS position (every 0.2 s), relative positions of other objects measured from the ego car (every 0.1 s, within 60 m)
- **Outputs**: Acceleration and steering angle
- **Success**: Travel 270 m without colliding and keep lateral error within 0.85 m (lane width 3.5 m, vehicle width 1.8 m)
- **Assumptions**: A map of the road is available. Data association (which measurement belongs to which object) is known. Other vehicles do not react to us.

| Symbol | Meaning | Value |
| --- | --- | --- |
| $e$ | True lateral error | |
| $\varepsilon$ | Lateral localization estimation error | |
| $\sigma_g$ | GPS noise standard deviation | 0.5 m |
| $T_g$ | GPS period | 0.2 s |
| $T$ | Control period | 0.05 s |
| $\sigma_\delta$ | Steering sensor noise | 0.5° |
| $b$ | GPS bias distance | |
| $L$, $v$ | Wheelbase, speed | 2.7 m, 10 m/s |

## 3. Mathematical Derivation

**Step 1. Estimation error adds directly to lateral error.** The controller does not know the true lateral error; it only sees the lateral error computed from the estimated pose.

$$
\hat e = e + \varepsilon \qquad (1)
$$

Even if the controller is perfect and drives $\hat e$ to 0, the car is still off by $-\varepsilon$. A Kalman filter's estimation error is uncorrelated with its estimate, so the variance of $e = \hat e - \varepsilon$ is the sum of the two variances.

$$
\sigma_e^2 = \sigma_{\hat e}^2 + \sigma_\varepsilon^2 \qquad (2)
$$

The first term can be reduced by the controller; the second term can only be reduced by the estimator.

**Step 2. Compute the filter error magnitude.** Looking only at the lateral axis, the state has two variables: lateral position and heading. Heading drifts with steering sensor noise and integrates with speed into lateral position. GPS measures lateral position. The steady-state Riccati equation of this second-order system has a closed-form solution.

$$
\sigma_\varepsilon^2 = \sqrt{2} r^{3/4} (v^2 q)^{1/4}, \qquad r = \sigma_g^2 T_g, \quad q = \left(\frac{v \sigma_\delta}{L}\right)^2 T \qquad (3)
$$

Here $r$ is the GPS uncertainty accumulated over 1 s, and $q$ is the heading uncertainty accumulated over 1 s. Simplifying, $\sigma_\varepsilon$ scales as $\sigma_g^{3/4}$: doubling GPS noise increases filter error by only 1.68x.

**Step 3. Position bias cancels out in relative spacing.** Suppose our longitudinal pose estimate is biased by $b$. When our own sensor observes the lead vehicle, the lead vehicle's position is formed by adding the relative distance $d$ to our estimated pose.

$$
\hat s_{\mathrm{lead}} - \hat s = (s + b + d) - (s + b) = d \qquad (4)
$$

Because the same bias appears on both sides, it cancels out. However, if the lead vehicle **broadcasts** its own position in map coordinates, there is no $b$ on its side. If we believe we are $b$ behind our true position, we stop exactly $b$ closer.

**Step 4. To cancel bias cleanly, track in a consistent frame.** Equation (4) is for a single instant, whereas tracking links positions across time. Whenever a GPS update jumps our estimated pose, other objects transformed into map coordinates jump with it, looking to the tracker like sudden motion. If pre- and post-update poses came from independent GPS measurements, object position noise grows to:

$$
\sigma_{\mathrm{track}} = \sqrt{\sigma_s^2 + \sigma_g^2} \qquad (5)
$$

With object sensor noise $\sigma_s = 0.3\text{ m}$ and GPS noise $0.5\text{ m}$, this becomes $0.58\text{ m}$. Therefore, tracking is done in the **odometry frame**: integrating wheel measurements drifts slowly without jumping. We transform into the map frame only right before planning.

**Step 5. When is it too late without prediction?** Without prediction, the car reacts only after the pedestrian enters the lane. Adding the stopping distance to the average wait time until the next planning cycle gives the limit. With planning period $T_p = 0.5\text{ s}$, the average wait is half a cycle.

$$
D_{\min} = \frac{v^2}{2 a_{\max}} + \frac{v T_p}{2} \qquad (6)
$$

At $10\text{ m/s}$ with $5\text{ m/s}^2$ braking, this is $12.5\text{ m}$.

## 4. Analysis and Predictions

> **Predictions**
> 1. True lateral error RMS is 0.24, 0.38, and 0.62 m at GPS noise 0.5, 1, and 2 m respectively (pre-computed from the combined controller-filter covariance for equation (2)).
> 2. A 1 m leftward GPS bias shifts the car 1 m to the right. A 1 m rearward bias leaves the gap to a directly sensed lead car unchanged, but shrinks the gap to a map-broadcast lead car by 1 m.
> 3. Without prediction, the car collides when a pedestrian enters within 12.5 m. With prediction, it does not collide regardless of distance.
> 4. Using raw unfiltered GPS nearly doubles the noise seen by the tracker. Collisions increase only when tracking in the map frame, not in the odometry frame.

## 5. Implementation

Each module is imported directly from the previous chapters. What is new in this chapter is the glue connecting them.

- [`stack.py`](stack.py): The entire loop. `drive` calls localization, tracking, prediction & planning, safety filter, and steering in sequence
- [`world.py`](world.py): Road, pedestrian, and cut-in vehicle; hidden from the stack
- [`run.py`](run.py): Four experiments and plots

Mapping predictions onto the ST graph is the most critical bridge. The tracker's 8-second predicted positions are converted to road coordinates, keeping only the time intervals overlapping the ego lane.

```python
states = track.future(TIMES) if predict else np.repeat(now, len(TIMES), axis=0)
s, d, _, _, half_s, half_d = lane_state(path, track, states)
inside = np.flatnonzero(np.abs(d) < HALF_WIDTH + half_d + SIDE)
```

Three **new failure modes appeared only after integration**, even though every module worked on its own:

1. **Changing its mind causes collisions.** The planner re-solves from scratch every 0.5 s. Flip-flopping between "go first" and "yield" leaves the car stopped in the middle of the crosswalk. Thus, once committed to going first and too close to stop comfortably, the car keeps that decision with a smaller margin; when far away, it demands the full margin again.
2. **Hard braking when already too late is worse.** Braking inside the no-stop zone halts the car right on the conflict point. In that case, clearing the zone quickly is safer.
3. **Relaxing all margins on fallback causes aggressive cut-ins.** When the planner was infeasible and relaxed every margin to re-solve, a yielding car tried to squeeze ahead through a narrow gap. All 8 collisions in 200 design runs were this case. Relaxing only the yield-side margin reduced collisions to 2 in the same 200 runs.

## 6. Experiments

### Ablating One Module at a Time

We ran 100 seeds varying the timing and speed of the pedestrian and cut-in car, excluding all seeds used during design. For a given seed, every configuration faces the exact same world and sensor noise.

![Ablating one module at a time](results/ablation.png)

| Configuration | Completed | Collisions | Lane Departures | Median Min Gap [m] | Median Max Lateral Error [m] | Median Travel Time [s] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Full stack | 100 | 0 | 5 | 2.06 | 0.54 | 40.7 |
| Perfect localization | 100 | 1 | 0 | 2.04 | 0.03 | 41.0 |
| Raw GPS without EKF | 100 | 1 | 7 | 2.15 | 0.66 | 40.6 |
| Raw GPS + map-frame tracking | 100 | 13 | 8 | 1.92 | 0.65 | 39.8 |
| No prediction | 100 | 33 | 5 | 0.80 | 0.58 | 27.2 |
| No decision hysteresis | 100 | 7 | 5 | 1.91 | 0.51 | 43.9 |
| No safety filter | 100 | 3 | 5 | 1.13 | 0.54 | 41.1 |

- **Prediction matters most.** Removing it causes one in three runs to collide. The shorter travel time is simply because the car does not yield.
- **Prediction 4 held.** Using the exact same raw GPS and changing only the tracking frame shifts collisions from 1 to 13.
- **Perfect localization does not reduce collisions.** What drops is lane departures. As shown in Step 3, localization error goes into lane keeping, not relative spacing.
- **Do not over-interpret small counts.** Zero out of 100 still allows a true collision rate up to ~3%. The 3 collisions without the safety filter or 7 lane departures without EKF are not statistically distinct from the full stack by themselves. The safety filter's effect is clearer in the median minimum gap dropping from 2.06 m to 1.13 m.

One full-stack run looks like this: yielding to the pedestrian, yielding to the cut-in car, and having the safety filter intervene when that car brakes hard.

![Single run story](results/story.png)

### GPS Noise Goes Into Lateral Error

![GPS noise and lateral error](results/lateral.png)

| GPS Noise [m] | Eq. (3) Filter Error [m] | Filter Error [m] | Perceived Lateral Error [m] | Combined via Eq. (2) [m] | Pre-computed True Error [m] | True Lateral Error [m] |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.25 | 0.119 | 0.122 | 0.101 | 0.158 | 0.153 | 0.160 |
| 0.5 | 0.200 | 0.206 | 0.138 | 0.248 | 0.240 | 0.250 |
| 1.0 | 0.337 | 0.345 | 0.191 | 0.394 | 0.384 | 0.397 |
| 2.0 | 0.567 | 0.568 | 0.265 | 0.627 | 0.622 | 0.626 |
| 4.0 | 0.954 | 0.923 | 0.371 | 0.994 | 1.018 | 0.989 |

Prediction 1 held within 5%. Combining the two columns closely matches the true lateral error, confirming equation (2). As GPS noise grows, filter error dominates, leaving little gain from stiffening the controller. Accordingly, the LQR in this chapter sets its steering cost to 10x the default so it chases estimation noise less.

### GPS Bias Depends on How You Observe Others

Filters reject zero-mean noise, not bias. On a straight road, we measured lateral error under leftward bias and stopping gap behind a parked car under rearward bias.

![Stopping behind a parked car](results/bias.png)

| GPS Bias [m] | Predicted Lateral Error [m] | Lateral Error [m] | Sensed Car: Predicted Gap [m] | Gap [m] | Broadcast Car: Predicted Gap [m] | Gap [m] |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.0 | 0.0 | -0.01 | 5.37 | 5.37 | 6.00 | 6.00 |
| 0.5 | -0.5 | -0.51 | 5.37 | 5.37 | 5.50 | 5.58 |
| 1.0 | -1.0 | -1.01 | 5.37 | 5.37 | 5.00 | 5.02 |
| 1.5 | -1.5 | -1.51 | 5.37 | 5.37 | 4.50 | 4.54 |
| 2.0 | -2.0 | -2.01 | 5.37 | 5.37 | 4.00 | 3.96 |
| 3.0 | -3.0 | -3.01 | 5.37 | 5.37 | 3.00 | 2.85 |

Prediction 2 held. Gap predictions start from the zero-bias measurement. The gap to a directly sensed car stays constant even at 3 m bias, whereas lateral error leaves the lane at just 0.85 m bias.

### Without Prediction, 12.5 m Is Too Late

We varied the distance remaining at constant speed when the pedestrian steps into the lane (20 trials per distance on a straight road).

![Pedestrian and prediction](results/pedestrian.png)

| Remaining Distance at Entry [m] | No Prediction: Collisions | Max Decel [m/s²] | With Prediction: Collisions | Max Decel [m/s²] |
| ---: | ---: | ---: | ---: | ---: |
| 3 | 20/20 | 5.0 | 0/20 | 2.8 |
| 6 | 19/20 | 5.0 | 0/20 | 2.5 |
| 9 | 17/20 | 5.0 | 0/20 | 2.5 |
| 12 | 7/20 | 5.0 | 0/20 | 2.5 |
| 15 | 1/20 | 5.0 | 0/20 | 2.5 |
| 18 | 0/20 | 5.0 | 0/20 | 2.3 |
| 21 | 0/20 | 5.0 | 0/20 | 2.8 |
| 25 | 0/20 | 4.4 | 0/20 | 2.8 |
| 30 | 0/20 | 3.1 | 0/20 | 2.8 |
| 40 | 0/20 | 2.6 | 0/20 | 1.4 |

Prediction 3 was half right. With prediction, there were zero collisions. Without prediction, the boundary is not sharp but spread between 6 m and 15 m. Equation (6) uses the average wait time, whereas the actual wait varies between 0 and 0.5 s, and tracking noise shifts the exact moment entry is detected.

## 7. Limitations

- **Single scenario.** Seeds vary only timing and speeds. Intersections, multiple pedestrians, and occlusions are not tested; 0 collisions applies only to this scenario.
- **Non-reactive agents.** Real drivers yield or abort cut-ins. Adding [IDM and MOBIL](../../06_prediction/02_idm_mobil/README.en.md) agents would make traffic interactive.
- **Known data association.** Matching measurements to tracks, missed detections, and false positives are not modeled.
- **Benign GPS error.** Real GPS errors drift with bias for seconds at a time, breaking lane keeping as shown above. Real vehicles therefore fuse lane markings or map features.
- **No lateral avoidance.** The path is fixed and only speed changes. Adding [Frenet Lattice](../../03_planning/04_frenet_lattice/README.en.md) would enable swerving around obstacles.
- **Hand-tuned margins and thresholds.** Planning margins, decision-hold distances, and tracker acceleration noise were tuned on design seeds.

## 8. Check Questions

<details>
<summary>Between reducing GPS noise from 1 m to 0.5 m and making the controller perfect, which reduces lateral error more?</summary>

At 1 m noise, filter error is 0.345 m and perceived lateral error is 0.191 m. A perfect controller removes the second term, reducing 0.397 m to 0.345 m. Reducing GPS noise to 0.5 m brings it down to 0.250 m. Improving estimation helps far more.
</details>

<details>
<summary>Why didn't perfect localization reduce collisions?</summary>

Because other objects are measured by the ego car's own sensors. In equation (4), ego localization error enters both the ego pose and the sensed object pose equally and cancels out in the relative gap. Collisions are governed by how well you predict the other agent's motion.
</details>

<details>
<summary>Why track in the drifting odometry frame instead of the more accurate map frame?</summary>

A tracker needs smooth motion, not globally accurate coordinates. The map frame is accurate on average but jumps at every correction, which the tracker misinterprets as target velocity. Odometry drift over a few seconds is tiny and disappears when transformed to the current map pose right before planning.
</details>

<details>
<summary>Why were there 33 collisions without prediction even though a safety filter was active?</summary>

The safety filter only checks objects currently in the ego lane. If a pedestrian enters inside the stopping distance, even maximum braking is too late. The filter protects the present; prediction protects the future.
</details>

## References

**Papers**

- S. Thrun et al., [Stanley: The Robot that Won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), Journal of Field Robotics, 2006<br>Shows the end-to-end system architecture integrating estimation, perception, planning, and control across 212 km of desert.
- C. Urmson et al., [Autonomous Driving in Urban Environments: Boss and the Urban Challenge](https://doi.org/10.1002/rob.20255), Journal of Field Robotics, 2008<br>Details how prediction and behavioral decision-making were connected in urban traffic and what failed.
- D. Moore et al., [Simultaneous Local and Global State Estimation for Robotic Navigation](https://doi.org/10.1109/ROBOT.2009.5152763), IEEE ICRA, 2009<br>Explains why smooth local frames and accurate global map frames are maintained separately — the basis for Step 4.

**Further Reading**

- [REP 105](https://www.ros.org/reps/rep-0105.html): ROS convention separating `map` and `odom` coordinate frames
- [Autoware](https://github.com/autowarefoundation/autoware): Open-source autonomous driving software using the same architecture
