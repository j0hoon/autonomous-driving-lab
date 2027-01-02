<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# RRT and RRT\*: CARLA Experiments

> **One-Line Summary**: Even in a parking lot, RRT stops at the first path it finds, while RRT\* shortens it to 5–6% above the shortest path. However, with 500 samples it mostly fails to find a path at all, and RRT\* still occasionally stays stuck on a long detour. Following the piecewise-linear paths directly, the CARLA car crashed eight times out of ten.
>
> **Name Origin**: RRT = Rapidly-exploring Random Tree
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator)
>
> **Original Doc**: [RRT and RRT\*](../../../03_planning/03_rrt_star/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/03_rrt_star/run.py --port 2000` (~2 min). Use `--replot` without a server, or `--plan` to regrow the trees

![CARLA view](results/carla.gif)

The thick white line is the planned path. Left follows an RRT path; right follows an RRT\* path. Recorded with [film_drives.py](film_drives.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| RRT does not improve with more samples | Stuck at 1.439x the shortest path | Rows of parked cars create multiple detour routes |
| RRT\* approaches the shortest path | 1.019x at 3,000 samples | Free space consists only of narrow aisles |
| Samples grow sharply as a passage narrows | Slope -1.47 | The wall thickness is 12.9 m (two rows of cars), not 4 m |
| Ignores the vehicle's turning limits | Only noted as a limitation, never driven | Driven with a real car body |

## 2. Test Conditions

- **Location**: Same map, start, and goal as [the A\* parking lot](../01_astar/README.en.md#2-test-conditions). Obstacles are inflated by 2 m, same as the original
- **Planning**: Imports [the original code](../../../03_planning/03_rrt_star/rrt_star.py) directly, keeping the 5 m step length, 5% goal bias, and 15 seeds. Precomputed without the server
- **Narrow passage**: Uses the 7.46 m gap between the two western rows of cars. Cars are inflated to shrink the gap down to 4, 2, 1, and 0.5 m. To prevent paths from leaking through other empty bays, we **added** a thin wall between the two rows. 40 seeds
- **Driving**: [Pure Pursuit](../../../02_control/02_pure_pursuit/README.en.md) at 3 m/s with a 3 m lookahead distance, running paths from seeds 0–4. RRT\* uses the fixed free-space area (Section 5). Because RRT does not model vehicle heading, the car starts aligned with the first segment

## 3. Predictions

> **Predictions**
> 1. RRT stays at the length of its first path. RRT\* shortens to around 1.02x the shortest path at 3,000 samples, just like the original.
> 2. Even with the same gap width, a thicker wall is harder to pass through. Pre-running with a **solid wall** of the same thickness instead of cars predicts 116, 296, 1,262, and 3,202 samples at remaining widths of 4, 2, 1, and 0.5 m—1.4–1.9x the original.
> 3. Pre-running with the kinematic model predicts that all ten paths overlap obstacles. Shortening the path leaves sharp corners, so RRT\* fares no better.

This section was written after the results were obtained: Prediction 1 carries over the original conclusion directly, while Predictions 2 and 3 are model calculations made without using CARLA results.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

![Trees, convergence, and narrow passage](results/trees.png)

### 4.1 Does increasing samples improve the path?

The shortest distance is 64.26 m. Values are median ratios to the shortest path, with the number of seeds (out of 15) that found a path in parentheses.

| Method | Original: 500 | Original: 3,000 | CARLA: 500 | CARLA: 1,000 | CARLA: 2,000 | CARLA: 3,000 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| RRT | 1.439 | 1.439 | None (3) | 1.568 (8) | 1.427 (13) | 1.416 (14) |
| RRT\*, original code | 1.108 | 1.019 | None (3) | 1.314 (8) | 1.092 (13) | 1.050 (14) |
| RRT\*, fixed area (Section 5) | 1.108 | 1.019 | None (3) | 1.314 (8) | 1.092 (13) | 1.057 (14) |

RRT's median looks like it decreases, but that is an **illusion**. Looking seed by seed tells a different story.

| Method | First Path (Median) | At 3,000 Samples (Median) | Largest Single-Seed Reduction | Seeds Detouring Around South End |
| --- | ---: | ---: | ---: | ---: |
| RRT | 1.404 | 1.404 | 0.000 | 10 / 14 |
| RRT\*, original code | 1.257 | 1.050 | 0.332 | 2 / 14 |

Across all 14 seeds, RRT did not shorten its first path at all. The median shifted only because seeds that found paths later were added to the pool. **Prediction 1 holds for RRT and is half right for RRT\*.** RRT\* does shorten paths, but plateaus around 1.05x rather than 1.02x—still comparable at the median to A\* on the same map (5.3% longer than shortest).

### 4.2 Narrow passage

| Remaining Width [m] | Original: Samples | Predicted (Solid Wall) | CARLA Lot: Samples | 90th Percentile |
| ---: | ---: | ---: | ---: | ---: |
| 4 | 62 | 116 | 104 | 252 |
| 2 | 190 | 296 | 225 | 535 |
| 1 | 758 | 1262 | 634 | 1350 |
| 0.5 | 2286 | 3202 | 2614 | 6135 |

**Prediction 2 got only the direction right.** The log-log slope is -1.54, steeper than -1 just like the original (-1.76 over the same widths). Yet the passage between cars was easier than a solid wall: it required fewer samples at all four widths, and half as many at 1 m. Given the spread across 40 seeds, only the difference at 1 m is statistically clear (rank-sum test p = 0.0001), whereas the differences at 4 m and 0.5 m could be chance. At 0.5 m, one seed failed to find a path even with 20,000 samples.

### 4.3 Can the car follow it?

| Path (Seeds 0–4) | Length [m] | Model: Max Lat. Error [m] | CARLA: Max Lat. Error [m] | Collided Runs | Reached Goal |
| --- | ---: | ---: | ---: | ---: | ---: |
| RRT | 87.9–100.7 | 0.91–3.86 | 0.94–2.48 | 4 of 5 | 1 |
| RRT\* | 66.7–68.9 | 1.36–2.22 | 0.62–1.70 | 4 of 5 | 1 |

**Prediction 3 mostly holds.** Eight of ten runs crashed and stopped. RRT\* paths are 22–32% shorter, yet no safer. Because a crashed car stops on impact, CARLA's smaller lateral error compared to the model does not mean better tracking.

Even the two runs that reached the goal were not safe: box-based calculation shows the car body overlapping the fence by 30 cm and a parked car by 49 cm. No collision sensor triggered, and the run overlapping a car did not even lose speed. The actual car corners are likely rounder than the bounding box so it grazed past, though we did not verify this.

## 5. Why It Changed

**One reason RRT\* fell short of 1.02x is detours.** Two of 14 seeds went around the south end instead of through the western gap and stayed above 1.2x. Rewiring only straightens existing branches; switching homotopy classes requires a better branch to grow through the gap. We did not investigate why the remaining seeds stayed at 1.04–1.06x.

**The code's free-space area becomes negative.** Eq. (4) for the neighbor radius uses the free-space area $A$. The original code subtracts each obstacle box's area one by one from the total area. When adjacent parked cars are inflated by 2 m, their boxes overlap and the overlapping regions are subtracted multiple times, turning $A$ into -296 m² instead of 723 m². Taking the square root of a negative number fails, so the radius stays clamped at the 5 m max step length instead of shrinking. The third row of the table fixes this area calculation. The results—1.050 and 1.057—are nearly identical, matching the answer to [Check Question 2](../../../03_planning/03_rrt_star/README.en.md#8-check-questions) that clamping the radius at 5 m preserves optimality and only slows computation.

**We did not verify why passing between cars is easier than a solid wall.** One candidate is that varying car lengths make the passage entrance wider than a straight solid wall.

**The reason for collisions** is the same as for [the A\* grid path](../01_astar/README.en.md#5-why-it-changed): the path bends sharply at a single point. The sharpest bends are 77–139 degrees for RRT and 80–98 degrees for RRT\*. In the same parking lot, [Hybrid A\*](../02_hybrid_astar/README.en.md), which knows the turning radius, drives through without colliding.

## 6. Limitations

- **Single start-goal pair**: The rate of getting stuck on detours may differ for other start-goal pairs.
- **Constructed narrow passage**: The gap was shrunk computationally by inflating cars and adding a thin wall; the car was not driven through the narrow gap in CARLA.
- **Only five seeds driven**: Too few to compare collision rates between RRT and RRT\*.
- **No path smoothing**: In practice, sharp corners are smoothed or branches are connected with Dubins curves.
