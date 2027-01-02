<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Comprehensive Planner Comparison: CARLA Experiments

> **One-Line Summary**: In a packed parking lot using the original controller gains, paths from A\* and RRT\*—which ignore the car's turning limits—overlap other cars or the fence in all 14 runs and physically collide in 13 of them. Hybrid A\*, which knows those limits, never collided once. On the city street, both Lattice and QP pass with over 0.59 m of clearance, and even on the exact same path, lateral error differs by 1.6–4.5x depending on the controller.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · RRT (Rapidly-exploring Random Tree) · QP (Quadratic Programming) · LQR (Linear Quadratic Regulator)
>
> **Original Doc**: [Comprehensive Planner Comparison](../../../03_planning/06_comparison/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/06_comparison/run.py --port 2000` (~4 min). Use `--replot` without a server

![CARLA view](results/carla.gif)

Following two paths in a parking lot (Town04) with the same Pure Pursuit controller. Left: the A\* path, crashing into the fence at the final corner. Right: the Hybrid A\* path. Recorded with [film_lot.py](film_lot.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| A\* paths collide under both controllers | Min clearance -0.10 / -1.86 m | On impact, the car physically stops |
| Pure Pursuit clears the RRT\* path, though from a single seed | Min clearance 1.02 m | Passes through tight gaps between parked cars instead of 2 walls; expanded to 6 seeds |
| Hybrid A\* produces the easiest path to track | Max lateral error 0.278 m | Turning radius in planning is matched to this car |
| Both road planners are safe | Min clearance 0.16–0.54 m | A curved city street rather than a straight road |
| Planner and controller cannot be chosen independently | 3–7x lateral error across controllers | The original doc did not retune the controllers |

## 2. Test Conditions

**Open space**: The parking lot from [the A\* experiment](../01_astar/README.en.md)—42.5 m × 64.1 m inside the Town04 fence, filled with parked cars leaving two empty bays per row. Drives from the west aisle to the east aisle at 3 m/s.

**Road**: The city street from [the path optimization experiment](../05_path_optimization/README.en.md), with curbside parked cars and three construction zones, driven at 8 m/s.

| Planner | Settings |
| --- | --- |
| A\* | 0.5 m grid, obstacles inflated by 2 m, same as original |
| RRT\* | 3,000 samples, obstacles inflated by 2 m, seeds 0–5 |
| Hybrid A\* | Forward only; body and turning radius matched to this car from [the parking-lot experiment](../02_hybrid_astar/README.en.md) |
| Lattice | 33 lateral target positions, speeds 6, 7, 8 m/s |
| QP | Solves all 8 left/right combinations and picks the lowest cost |

- **Controllers**: Pure Pursuit and LQR. **Original gains** use the exact values from the original doc (lookahead distances 3 m and 6 m; LQR $q$ = 1, $r$ = 10). **Tuned gains** use the model-tuned values for this car from [the controller comparison](../../02_control/06_comparison/README.en.md), without retuning on these two roads
- **Overlap vs. collision**: We record separately when the car and obstacle bounding boxes overlap and when CARLA's collision sensor triggers. Bounding boxes include side mirrors and have square corners, making them slightly larger than the actual car
- **One fix in RRT\***: The original code sums obstacle areas individually to compute free space, which turns negative in a parking lot where inflated obstacles overlap and breaks the formula. As in [the RRT\* experiment](../03_rrt_star/README.en.md), overlapping area is counted only once

## 3. Predictions

We first simulated the same paths and controllers with [the kinematic model](../02_hybrid_astar/slow_drive.py) (parking lot) and [the model of this car](../../twin.py) (road).

> **Predictions**
> 1. A\* and RRT\* paths **fail even before tracking begins**: even following the path with zero error overlaps obstacles by 0.22–1.76 m. Under original gains, all 7 paths overlap with both controllers.
> 2. Hybrid A\* clears the lot under both controllers with original gains, with min clearances of 0.11 and 0.16 m.
> 3. With tuned gains, Pure Pursuit clears RRT\* seeds 2, 3, and 4, whereas Hybrid A\* actually grazes a bounding box.
> 4. On the road, all eight cases pass with over 0.45 m clearance, and LQR has larger lateral error than Pure Pursuit.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Open space

![Parking lot](results/lot.png)

Values are max lateral error / min clearance [m]. For RRT\*, counts show how many of 6 seeds had no box overlap.

| Planner | Plan Time [ms] | Controller | Original Exp. | Pred., Orig. Gains | CARLA, Orig. Gains | Pred., Tuned Gains | CARLA, Tuned Gains |
| --- | ---: | --- | --- | --- | --- | --- | --- |
| A\* | 33 | Pure Pursuit | 1.924 / -0.10 | Overlap | **Collision** | Overlap | Overlap |
| | | LQR | 5.397 / -1.86 | Overlap | **Collision** | Overlap | **Collision** |
| RRT\* | 1501–1670 | Pure Pursuit | 0.432 / 1.02 | 0 / 6 | 0 / 6 (5 collisions) | 3 / 6 | 3 / 6 (2 collisions) |
| | | LQR | 2.909 / 1.54 | 0 / 6 | 0 / 6 (6 collisions) | 0 / 6 | 0 / 6 (6 collisions) |
| Hybrid A\* | 1032 | Pure Pursuit | 0.278 / 0.59 | 0.31 / 0.11 | **0.30 / 0.14** | Overlap | Overlap |
| | | LQR | 2.031 / 0.60 | 0.87 / 0.16 | 1.15 / 0.18 | 0.87 / 0.20 | 1.13 / 0.19 |

**Predictions 1–3 all hold.** Across all 32 runs, the model predicted overlap vs. clear with 100% accuracy.

- **RRT\*'s original success owed to the environment.** In the original doc, one seed cleared with 1.02 m to spare. Between two walls there is room to cut corners smoothly; between parked cars there is not.
- **RRT\* success depends on the seed.** Tuned Pure Pursuit clears only half the seeds, and even those three have widely varying clearances of 0.10, 0.20, and 0.45 m.
- **LQR failed every A\* and RRT\* path.** Most crashed at the very first corner, because LQR only inspects curvature at the current position and turns only after passing the bend.
- **Even a good path is picky about controllers.** On the Hybrid A\* path, tuned Pure Pursuit grazed a bounding box by 1 cm on the final turn. No collision sensor fired, but it must still be counted as a failure—likely because increasing lookahead from 3 m to 4 m cut the inside of the turn harder, raising max lateral error from 0.30 m to 0.52 m.

### 4.2 Road

![Road](results/street.png)

Values are max lateral error / min clearance [m].

| Planner | Plan Time [ms] | Max Curvature [1/m] | Gains | Controller | Original Exp. | Predicted | CARLA |
| --- | ---: | ---: | --- | --- | --- | --- | --- |
| Lattice | 5558 (full drive) | 0.050 | Original | Pure Pursuit | 0.057 / 0.28 | 0.123 / 0.63 | 0.126 / 0.64 |
| | | | Original | LQR | 0.293 / 0.16 | 0.261 / 0.64 | 0.311 / 0.59 |
| | | | Tuned | Pure Pursuit | - | 0.055 / 0.66 | **0.054 / 0.66** |
| | | | Tuned | LQR | - | 0.326 / 0.45 | 0.241 / 0.61 |
| QP | 242 (8 QPs) | 0.092 | Original | Pure Pursuit | 0.120 / 0.54 | 0.397 / 0.84 | 0.393 / 0.84 |
| | | | Original | LQR | 0.539 / 0.37 | 0.493 / 0.80 | 0.629 / 0.81 |
| | | | Tuned | Pure Pursuit | - | 0.178 / 0.85 | **0.175 / 0.86** |
| | | | Tuned | LQR | - | 0.441 / 0.83 | 0.582 / 0.83 |

**Prediction 4 holds.** The personality of both planners stays the same: Lattice generates gentler curves closer to obstacles, while QP has nearly double the curvature with wider clearance. LQR values differ from the model by 5–14 cm; since Pure Pursuit matches within 4 mm, the discrepancy lies in how LQR interacts with the car rather than the path, though we did not investigate the cause.

## 5. Why It Changed

**Inflating obstacles cannot rescue piecewise-linear paths.** We checked in the model whether A\* and RRT\* could be saved simply by inflating obstacles more.

| Inflation [m] | A\* | RRT\*: Seeds Finding a Path | RRT\*: Seeds Driven Without Overlap |
| ---: | --- | ---: | ---: |
| 2 | Overlap | 6 / 6 | 3 / 6 |
| 2.3 | Overlap | 5 / 6 | 0 / 6 |
| 2.6 | No path | 0 / 6 | 0 / 6 |

The car's front bumper sits 3.8 m ahead of the rear axle. Making a point-planned path safe at any heading would require almost 4 m of inflation, closing off the gaps completely first. Passing through tight spaces requires planning vehicle heading too. The original conclusion that "a vehicle model must enter somewhere" shifts here from an option to a requirement.

**Tuning controllers exposes the gap rather than flipping rankings.** On the road, tuning cut Pure Pursuit's lateral error by more than half (Lattice: 0.126 to 0.054 m; QP: 0.393 to 0.175 m), while LQR improved only slightly. The original doc's caveat that "tuning could reduce LQR error" is true, yet without looking ahead it still falls short on sharper paths.

## 6. Limitations

- **Static obstacles only**: Moving vehicles are covered in [Speed Planning](../07_speed_planning/README.en.md) and [Prediction](../../06_prediction/01_imm/README.en.md).
- **One start-goal pair per site**: With one scenario per location, small margins cannot establish strict rankings. Multiple seeds were run only for RRT\*.
- **Forward driving only**: Reversing—Hybrid A\*'s signature strength—is tested in [the parking experiment](../02_hybrid_astar/README.en.md).
- **Exact map and vehicle localization**.
- **Computation time**: Measured in Python on a machine shared with multiple simulators. Lattice sums replanning times every 0.2 s across the whole drive, so it is not directly comparable to QP.
