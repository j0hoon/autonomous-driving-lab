<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Frenet Lattice Planner: CARLA Experiments

> **One-Line Summary**: Lateral acceleration during lane changes follows the formula in CARLA as well—provided steering starts early. Otherwise, the peak exceeds the formula by up to 43%. Adding more candidates still fails to consistently improve driving quality, and finer sampling makes the car return near the lane boundary instead of moving to the center of the adjacent lane.
>
> **Name Origin**: Frenet = named after mathematician Jean Frédéric Frenet, who formulated the moving frame along a curve · Lattice = a regular grid of trajectory candidates
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · LQR (Linear Quadratic Regulator)
>
> **Original Doc**: [Frenet Lattice Planner](../../../03_planning/04_frenet_lattice/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/04_frenet_lattice/run.py --port 2000` (~3 min). Use `--replot` without a server, or `--plan` to re-run planning

![CARLA view](results/carla.gif)

Driving at 10 m/s in the middle lane of the Town04 highway past stopped cars and a slow vehicle. Left: 33 lateral candidates; right: 3 lane-center candidates. Recorded with [film_lanes.py](film_lanes.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| Doubling lane-change duration cuts lateral acceleration to 1/4 | Within 2% of formula | The car does not track the plan perfectly |
| Curves add $v^2\kappa$ lateral acceleration | 2 m/s² at 50 m radius, 10 m/s | The actual curve has a 90 m radius |
| More candidates scale runtime linearly without steadily improving motion | 1.0 ms for 27; 12.4 ms for 585 | Obstacles are full cars, not points, and one is moving |
| Dense candidates hug limits and hit infeasible moments | Failed in 3 of 6 cases | Adjacent lanes for dodging are wider |

On a marked multi-lane road, one more question arises: **which lane is the dodging car actually in?**

## 2. Test Conditions

- **Road**: Town04 highway, 3.5 m lane width. We verified the direction of adjacent lanes every 10 m on the map

| Segment | Used For | Left Lane | Right Lane |
| --- | --- | --- | --- |
| Straight (320 m) | Lane change, avoidance | Same direction 100% | Same direction 100% |
| 90 m radius left curve | Lane change | Same direction 100% | Shoulder |

- **Lane change**: Shifting 3.5 m into the left lane at 10 and 15 m/s
- **Avoidance**: Driving 300 m at 10 m/s. A stopped car sits 60 m ahead in the same lane, another stopped car sits 215 m ahead in the right lane, and a slow car starts 110 m ahead moving at 5 m/s. We catch up to the slow car right beside the second stopped car
- **Planning**: Imports [the original planner](../../../03_planning/04_frenet_lattice/lattice.py) directly with the same candidate counts, costs, and 0.3 m margin. Only the road representation changes: [moving_road.py](moving_road.py) covers each car with 3 disks and advances the slow car at each candidate timestamp to measure distance
- **Driving**: Plans are precomputed and saved; CARLA only tracks them. Steering uses [the LQR tuned for CARLA](../../02_control/06_comparison/README.en.md), and speed feeds back on planned position and velocity
- **Other vehicle**: The slow car holds 5 m/s via per-step velocity commands and neither reacts nor yields

## 3. Predictions

Plugging this road's parameters into Eq. (6) of the original document gives

$$
a_{max} \approx v^2\kappa + \frac{10}{\sqrt{3}}\frac{D}{T^2} \qquad (1)
$$

At a 90 m radius, $v^2\kappa$ is 1.11 m/s² at 10 m/s and 2.50 m/s² at 15 m/s.

> **Predictions**
> 1. Peak lateral acceleration follows Eq. (1). Changing lanes on the curve at 15 m/s gives 3.76 m/s² even over 4 s, exceeding the 2.5 m/s² comfort threshold.
> 2. Planning time scales linearly with the number of candidates.
> 3. Denser candidates produce more scenes with infeasible replanning moments.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Lane-change duration

![Lane-change lateral acceleration](results/lane_change.png)

Dashed lines show the formula; solid lines show CARLA ("Early steer" from Section 5). Values are peak lateral acceleration [m/s²].

| Speed [m/s] | $T$ [s] | Straight: Predicted | Straight: As-Is | Straight: Early Steer | Curve: Predicted | Curve: As-Is | Curve: Early Steer |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 2 | 5.05 | 6.46 | 4.97 | 6.16 | 7.36 | 6.04 |
| 10 | 3 | 2.25 | 2.74 | 2.30 | 3.36 | 3.86 | 3.41 |
| 10 | 4 | 1.26 | 1.45 | 1.28 | 2.37 | 2.57 | 2.41 |
| 10 | 6 | 0.56 | 0.59 | 0.57 | 1.67 | 1.71 | 1.68 |
| 15 | 2 | 5.05 | 7.20 | 5.76 | 7.55 | 9.88 | 8.38 |
| 15 | 3 | 2.25 | 2.90 | 2.50 | 4.74 | 5.45 | 5.06 |
| 15 | 4 | 1.26 | 1.46 | 1.33 | 3.76 | 4.00 | 3.88 |
| 15 | 6 | 0.56 | 0.57 | 0.56 | 3.06 | 3.08 | 3.08 |

The original experiment measured the planned trajectory itself; here we measure the **car** tracking that trajectory. "As-Is" uses the tuned LQR unchanged.

- **Prediction 1 held only for leisurely lane changes.** At 6 s it is within 6%, but at 2 s it exceeds the formula by 19–43% because the car lags behind the plan and then overcorrects all at once (Section 5).
- With early steering, all runs of 3 s or longer come within 12%, and 2 s at 10 m/s comes within 2%. At 15 m/s and 2 s, it is still 11–14% high.
- **The curve conclusion holds.** At 15 m/s, even a 6 s lane change reaches 3.08 m/s², above the 2.5 m/s² comfort limit. To change lanes on this curve comfortably, you must slow down rather than stretch the duration: at 10 m/s, 4 s yields 2.41 m/s².

### 4.2 Are more candidates better?

![Avoidance](results/avoidance.png)

Red shows other vehicles (lighter red is the slow car); blue boxes show the ego vehicle as it passes beside them.

| Lateral Candidates | Total Candidates | Original: Plan [ms] | CARLA Scene: Plan [ms] | Original: $\int \text{jerk}^2$ | CARLA Scene: $\int \text{jerk}^2$ | CARLA: Body Clearance [m] | Time Straddling Lane Line | $\lvert d \rvert$ Beside Stopped / Slow Car [m] |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 27 | 1.0 | 4.9 | 20.2 | 15.2 | 0.47 | 26% | 2.80 / 3.13 |
| 9 | 81 | 2.1 | 12.8 | 28.7 | 24.4 | 0.53 | 33% | 2.75 / 2.86 |
| 33 | 297 | 6.3 | 39.3 | 13.0 | 22.9 | 0.50 | 34% | 2.73 / 2.83 |
| 65 | 585 | 12.4 | 85.5 | 23.7 | 21.3 | 0.52 | 35% | 2.73 / 2.79 |
| 3 (lane centers) | 27 | - | 4.8 | - | 15.5 | 0.46 | 27% | 2.77 / 2.99 |

All seven runs with varying candidate counts passed cleanly without colliding in CARLA. Deviation from the plan stayed within 1 cm laterally and 22 cm longitudinally.

- **Prediction 2 holds.** Increasing candidates by 21.7x increases runtime by 17x. Being 5–7x slower than the original is due to more distance checks per step: obstacle disks increased from 3 to 9, and ego disks from 3 to 5. Because the machine was shared with other workloads, only ratios are meaningful.
- **More candidates do not make it better.** The integrated squared jerk is smallest with 3 candidates.
- **Dense candidates dodge only as much as strictly needed.** The adjacent lane center is at 3.5 m, yet the car only moves out to 2.7–2.8 m because the $d_f^2$ term makes closer candidates cheaper. Even restricting candidates to the three lane centers stops at 2.77 and 2.99 m, because the planner already switches to a return trajectory before clearing the car. In short, this planner briefly **swerves around** obstacles rather than **changing lanes**, straddling the lane line for a quarter to a third of the 300 m drive.

### 4.3 Varying the scenes

We planned (without driving in CARLA) across 20 scenes with randomized vehicle positions and slow-car speeds.

| Lateral Candidates | Scenes with an Infeasible Moment | Still Failed Using Previous Trajectory | $\int \text{jerk}^2$: Median (10–90%) | Time Straddling Lane Line [%] |
| ---: | ---: | ---: | ---: | ---: |
| 3 | 0 | 0 | 14.2 (11.9–16.8) | 28 |
| 9 | 1 | 1 | 15.4 (11.4–27.6) | 33 |
| 33 | 10 | 1 | 16.0 (13.2–25.3) | 35 |
| 65 | 13 | 1 | 13.4 (11.9–23.9) | 35 |
| 3 (lane centers) | 0 | 0 | 14.3 (12.7–17.6) | 29 |

**Prediction 3 holds.** Scenes hitting an infeasible moment rise from 0 with 3 candidates to 13 with 65. Falling back to the previous trajectory completes at least 19 of the 20 scenes. Integrated squared jerk still does not decrease monotonically with candidate count.

All failures occurred in the exact same single scene: the ego car tries to pass the slow car on the right and gets trapped between the slow car and the stopped car in the right lane. Because the planner only looks 5 s ahead and has no candidates slower than 7 m/s, by the time it sees the trap it cannot stop. The 3-candidate and lane-center planners passed on the left in that scene instead.

## 5. Why It Changed

**Why lateral acceleration exceeded the formula.** LQR steers using the curvature at **the car's current position**, yet it takes time for the chassis to yaw after receiving a command. This car's yaw lag $0.78v/(cg)$ is 0.057 s at 10 m/s and 0.085 s at 15 m/s ([Vehicle Measurement](../../00_vehicle_measurement/README.en.md)). That delay lets the car drift outside the path, and feedback then steers harder to catch up.

We changed LQR to read curvature at **where the car will be when it responds**. The preview time was set to the yaw lag plus 0.1 s, tuned on the straight-road model (`--tune`) without using the curve. Adding 0.15 s was slightly better at 15 m/s but worse at 10 m/s.

Max lateral error on the 2 s lane change dropped from 20–22 cm to 3–8 cm, and peak lateral acceleration moved back toward the formula along with it. The formula was not wrong—tracking was simply late. We did not separately investigate why an extra 0.1 s beyond the yaw lag was needed.

## 6. Limitations

- **Planning and driving are decoupled**: Replanning starts from the previous plan's state rather than the car's actual state. On slippery roads, it would need to start from the actual state.
- **Known future of other vehicles**: Planning assumed exact knowledge of the slow car's speed; in practice [prediction](../../06_prediction/01_imm/README.en.md) is required.
- **No rear-approaching traffic**: There were no cars approaching from behind in adjacent lanes; this planner does not judge whether a lane change is safe with respect to rear traffic.
- **Does not stay within lanes**: Time spent straddling a lane line is not penalized in the cost.
- **High-grip tires**: CARLA's default tires hold up to 1.7 g. Attempting a 10 m/s² 2-second lane change in a real car would skid.
