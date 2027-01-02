<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Hybrid A\*: CARLA Experiments

> **One-Line Summary**: In a packed parking lot, a CARLA car follows the Hybrid A\* path directly (max lateral error 0.29 m, no collisions). The space needed to turn around also matches the formula within 1 cm. However, the obstacle-aware heuristic barely helped in the parking lot until we gave it the car's width, and reverse parking only works once the planner can connect the final segment in reverse.
>
> **Name Origin**: Hybrid A\* = mixing grid search (A\*) with continuous vehicle motion. A\* stands for "A-star," with an asterisk denoting optimality.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator)
>
> **Original Doc**: [Hybrid A\*](../../../03_planning/02_hybrid_astar/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/02_hybrid_astar/run.py --port 2000` (~3 min). Use `--replot` without a server, or `--plan` to re-run planning

![CARLA view](results/carla.gif)

Backing into an empty bay in the Town04 parking lot. The thick white line is the planned path. Left shows the same drive from above; right shows it from behind the car. Recorded with [film_parking.py](film_parking.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| The obstacle-aware heuristic sharply reduces expanded nodes | From 10,696 down to 2,071 | Instead of long solid walls, there are gaps between parked cars |
| The space required to turn around driving forward only is Eq. (6) | 6.70 m | The car is longer and turns less sharply |
| A car can follow a Hybrid A\* path | Max lateral error 0.28 m; A\* gets 1.92 m and collides | A real car body with tires |
| Allowing reverse finds a solution even in tight spaces | Found a solution 5 m from a wall | Only planned before; never actually driven in reverse |

## 2. Test Conditions

- **Location**: Same map as [the A\* parking lot](../01_astar/README.en.md#2-test-conditions)—42.5 m × 64.1 m inside the fence with 50 parked cars and aisles roughly 5–6 m wide
- **Vehicle**: Tesla Model 3. Wheelbase 3.005 m; planning steering angle is 30 degrees, same as the original. The body is 2.16 m wide (including mirrors) and 4.79 m long, covered by 5 disks of radius 1.18 m
- **Planning**: Imports [the original code](../../../03_planning/02_hybrid_astar/hybrid_astar.py), changing only the turning radius. Paths are planned ahead of time and only driven in CARLA
- **Reversing**: The shared [bridge.py](../../bridge.py) only drives forward, so we built [slow_drive.py](slow_drive.py). It splits the path into forward and reverse segments, stopping at each transition to turn the wheels before moving again. Because the rear axle of a reversing car moves identically to **a car driven by someone facing backward and steering in the opposite direction**, we pass the heading rotated by 180 degrees to [Pure Pursuit](../../../02_control/02_pure_pursuit/README.en.md) and flip the sign of the steering angle
- **Speed**: The tracking comparison uses 3 m/s and a 3 m lookahead distance, matching the original. Parking uses 1.5 m/s forward, 1 m/s in reverse, and a 1.5 m lookahead distance. The 1.5 m lookahead was tuned on non-parking paths (a straight line and a quarter-circle) by reversing the kinematic model (`--tune`)

## 3. Predictions

**Turning radius.** From Eq. (1) of the original document,

$$
R = \frac{L}{\tan 30^\circ} = \frac{3.005}{0.577} = 5.20 \text{ m} \qquad (1)
$$

This is larger than the original car's 4.68 m.

**Space to turn around.** In Eq. (6) of the original document, $L$ was the distance to the center of the frontmost disk. For this car, that distance is 3.33 m and the disk radius $r_c$ is 1.18 m.

$$
d_{min} = \sqrt{R^2 + 3.33^2} + r_c = 6.18 + 1.18 = 7.36 \text{ m} \qquad (2)
$$

Computing from the front outer corner of the car body also yields 7.35 m.

> **Predictions**
> 1. The obstacle-aware heuristic cuts node expansions to a fraction.
> 2. Closer than 7.36 m to the fence, no forward-only solution exists; an actual car turning at full steering angle will also hit if closer.
> 3. Pre-running with the kinematic model gives a max lateral error of 0.29 m for Hybrid A\*, while A\* gets 1.69 m and collides.
> 4. Because speed is low and tire slip is negligible, reversing will also match the model.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Obstacle-aware heuristic

| Heuristic | Original: Expanded Nodes | Predicted | CARLA Lot: Expanded Nodes | 30 Random Pairs: vs. Straight-Line (10–90%) | Pairs Fewer than Straight-Line |
| --- | ---: | ---: | ---: | ---: | ---: |
| Straight-line | 10696 | Baseline | 696 | 1.00 | 0 |
| Obstacle-aware distance table (original) | 2071 | A fraction | 896 | 0.95 (0.82–1.10) | 19 |
| Distance table with vehicle width | - | - | 286 | 0.79 (0.38–0.99) | 27 |

**Prediction 1 failed.** On the plotted pair, the original distance table actually expanded *more* nodes, and across 30 pairs its median reduction was only 5%. The third row is the fixed distance table after diagnosing the cause (Section 5).

### 4.2 Space to turn around

In the open space at the south end of the parking lot, the car started facing the west fence head-on. We first planned forward-only paths, then drove the CARLA car at 1 m/s with the steering held at 30 degrees.

| Distance to Fence [m] | Forward-Only Solution | Predicted: Remaining Clearance [m] | CARLA: Remaining Clearance [m] | CARLA: Turning Radius [m] |
| ---: | --- | ---: | ---: | ---: |
| 7.2 | None | -0.15 | Contact | - |
| 7.4 | Found | +0.05 | +0.06 | 5.18 |
| 7.6 | Found | +0.25 | +0.26 | 5.18 |

**Prediction 2 holds.** Both the planning boundary and the actual physical contact boundary lie between 7.2 m and 7.4 m. Remaining clearance matches the prediction within 1 cm, and the turning radius matches the 5.20 m planning value within 3 cm.

### 4.3 Can the car follow it?

![Search and tracking](results/search.png)

3 m/s, 3 m lookahead distance.

| Path | Original: Max Lat. Error [m] | Original: Clearance [m] | Predicted (Model): Max Lat. Error [m] | Predicted (Model): Body Clearance [m] | CARLA: Max Lat. Error [m] | CARLA: Body Clearance [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A\* | 1.92 | -0.10 | 1.69 | -1.30 | 1.86 | **Collided and stopped** |
| Hybrid A\* | 0.28 | 0.59 | 0.29 | -0.01 | 0.29 | 0.00 |
| Hybrid A\*, 0.25 m planning margin | - | - | 0.27 | 0.33 | 0.26 | 0.32 |

**Prediction 3 holds.** Lateral error is nearly identical to the original. However, because this parking lot is tight, a 0.29 m lateral error uses up all the clearance: on the second row, no collision sensor triggered, yet box-computed clearance was 0 cm. Inflating obstacles by 0.25 m during planning restores 0.32 m of clearance.

### 4.4 Reverse parking

![Parking from four starting poses](results/parking.png)

The green box is the target bay. Starting from four locations, the car backs in so its nose faces the aisle. **With the original code, even expanding 8,000 nodes finds no solution**, because the goal can only be reached via the final Dubins curve, which is forward-only.

Adding a reverse curve (Section 5) solves all four cases. "Initial plan" below is that result. Starting facing north gave similar results and is included only in the full table.

| Start | Plan | Segments | Final Heading Error, Model [deg] | CARLA [deg] | Final Lon. / Lat. Error, CARLA [cm] | Body Clearance, CARLA [m] |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| West aisle | Initial plan | 2 | +4.4 | +4.7 | +3 / +1 | 0.23 |
| West aisle | Fixed plan | 2 | -0.9 | -0.8 | +3 / -2 | 0.42 |
| Center aisle, facing south | Initial plan | 2 | -4.5 | -4.7 | +5 / -4 | 0.25 |
| Center aisle, facing south | Fixed plan | 4 | -0.9 | -1.0 | +2 / -2 | 0.74 |
| East aisle | Initial plan | 3 | +3.1 | +3.2 | +4 / +1 | -0.06 |
| East aisle | Fixed plan | 3 | -1.0 | -0.9 | +6 / -2 | 0.50 |

**Prediction 4 holds.** Final headings in the model and CARLA agree within 0.5 degrees, and no collision sensor triggered in any of the eight runs. In the east-aisle initial plan, however, box-computed clearance was -0.06 m. The overlap occurs at the front corner of the car, where the 2.16 m bounding box includes the side mirror that is not physically at the bumper; computing with the 1.85 m mirrorless width leaves +0.07 m. We did not investigate why clearance was 13 cm tighter than the model's 0.07 m.

Allowing reverse 5 m in front of the fence lets the car back up and pull out in two segments with 0.67 m of body clearance throughout—matching the original conclusion.

## 5. Why It Changed

**Why the heuristic did not help.** First, we separated whether the vehicle or the map was responsible. Solving [the original two-wall map](../../../03_planning/02_hybrid_astar/README.en.md#61-obstacle-aware-heuristic) with this vehicle drops expansions from 11,341 to 1,406, reproducing the original conclusion. So the map is the cause. The original distance table assumes a passage is navigable if 0.5 m is clear on each side. Because a parking lot has many such narrow gaps between adjacent parked cars, the distance table trusted **shortcuts squeezing between parked cars**. Blocking cells where half the car width (1.08 m) does not fit produced the third row of Section 4.1.

**Why parking failed and the fix.** A reverse Dubins curve is identical to rotating both poses by 180 degrees and finding a forward Dubins curve. [parking.py](parking.py) tries both and picks the cheaper one.

**Why the car ended up crooked and the fix.** The initial plan parked 3–5 degrees crooked, and the model showed the exact same angle—so it is a planning-and-tracking issue, not tires or CARLA. The initial plan finishes inside the bay while still turning along an arc. Because Pure Pursuit looks 1.5 m ahead, it straightens out the end of the arc early and runs out of distance to correct. Splitting the goal so the car **aligns 2.5 m in front of the bay and backs in straight**, while also adding a 0.25 m obstacle margin, gives the "Fixed plan" rows in the table. Heading error dropped to around 1 degree.

## 6. Limitations

- **Path shape is still rough**: Paths wiggle and sometimes add extra gear changes; in practice, a smoothing step follows planning.
- **Not optimal**: Node counts also depend on when the final analytic curve first connects, which is why we compared across 30 pairs rather than one.
- **Exact localization**: Vehicle state comes from simulator ground truth; 1-degree and few-centimeter accuracy degrades with real sensors.
- **Simple scene**: No moving vehicles or pedestrians, and all four starting poses enter the same parking bay.
