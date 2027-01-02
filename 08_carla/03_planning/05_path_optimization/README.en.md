<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Optimization-Based Path Planning: CARLA Experiments

> **One-Line Summary**: Even on a city street lined with parked cars, the smoothing gain matches the formula exactly (at 20 m wavelength: 0.340 planned, 0.331 actually driven), and cost varies by 3.7x depending on left/right passing choices. The heuristic of picking "whichever side requires less deviation at each obstacle" works when obstacles are 20 m apart, but fails at 14 m.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · QP (Quadratic Programming) · OSQP (Operator Splitting Quadratic Program, a QP solver)
>
> **Original Doc**: [Optimization-Based Path Planning](../../../03_planning/05_path_optimization/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/05_path_optimization/run.py --port 2000` (~6 min). Use `--replot` without a server

![CARLA view](results/carla.gif)

Passing three construction zones in a city (Town10HD) at 8 m/s. Left: the lowest-cost choice; right: the highest-cost choice. Both are "optimal solutions" to the QP. Recorded with [film_street.py](film_street.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| Smoothing acts as a low-pass filter with the gain of Eq. (5) | 0.340 at 20 m wavelength | Even if the plan matches, the car might not follow it identically |
| Cost depends heavily on left/right passing choices | Worst choice is 2.9x | Parked cars and curbs narrow the right-hand corridor |
| Picking the smaller deviation per obstacle can work | Worked at ~40 m obstacle spacing | City obstacles are closer; the original doc warned it could fail then |
| Runtime scales with point count plus a fixed overhead | ~6 + 0.0043N ms | More obstacles activate more constraints |

## 2. Test Conditions

- **Road**: 190 m city street in Town10HD, curving left starting at 92 m. The curb is 3.75 m to the right of lane center and the yellow centerline is 5.25 m to the left; neither line is crossed
- **Obstacles**: 7 cars parked along the curb, 2 cars already on the map, and 3 construction zones made of a sign and two cones. Positions and sizes are read from CARLA bounding boxes
- **Parked cars before and after the second construction zone**: Spacing to the construction zone is varied across 20, 15.5, and 14 m; everything else stays the same
- **Choices**: Parked cars are always passed on the left. Each of the three construction zones can be passed left or right, giving 8 combinations
- **Planning**: Uses [the original `corridor` and `solve`](../../../03_planning/05_path_optimization/path_qp.py) unchanged, with the same weights. The corridor adds a 0.3 m margin on top of the car's half-width including side mirrors
- **Driving**: 8 m/s with [Pure Pursuit tuned for this car](../../02_control/06_comparison/README.en.md) (5 m lookahead distance, slip-angle compensation)
- **Smoothing**: On an empty straight stretch of the Town04 highway, a sine wave of 0.5 m amplitude is given as the reference, with $w_2/w_0$ = 200 at 10 m/s
- **Differences from the original experiment**: Actual shaped cars and construction zones instead of three circles, and a curved road

## 3. Predictions

We use the original equations directly. Driving predictions come from running the same paths through [the model of this car](../../twin.py).

> **Predictions**
> 1. The amplitude of the driven path also follows [Eq. (5) of the original doc](../../../03_planning/05_path_optimization/README.en.md#3-derivation). Additional error from the car is 3% at 20 m wavelength (0.340 to 0.329) and zero from 40 m onward.
> 2. Costs across the eight choices spread by roughly 3x.
> 3. At 20 m spacing between the construction zone and parked cars, picking the smaller deviation each time (R-R-R) is best; at 15.5 m, it loses to R-L-R.
> 4. Max lateral error is 18 cm, and all eight choices pass with over 0.6 m of clearance.

The 15.5 m spacing in Prediction 3 was **deliberately chosen** to test the caveat left in the original doc: estimating box sizes placed the crossover right around there (211.8 vs. 206.4).

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Smoothing

| Wavelength [m] | Original Exp.: Plan | Predicted: Plan, Eq. (5) | Predicted: Driven Path | CARLA: Driven Path |
| ---: | ---: | ---: | ---: | ---: |
| 20 | 0.340 | 0.340 | 0.329 | 0.331 |
| 25 | 0.557 | 0.557 | 0.554 | 0.557 |
| 40 | 0.892 | 0.892 | 0.892 | 0.892 |
| 80 | 0.992 | 0.992 | 0.992 | 0.992 |

**Prediction 1 holds.** Values are output amplitude divided by reference amplitude. Whatever oscillation the QP lets through, this car follows faithfully—which also means any wiggle left in the plan is felt directly by passengers.

### 4.2 Left/right selection

![Left/right selection](results/sides.png)

This is the road with 20 m spacing between the second construction zone and parked cars. All eight combinations were driven.

| Passing Sides | Cost | Max Lateral Pos. [m] | Max Lat. Error, Pred. [cm] | CARLA [cm] | Min Clearance, Pred. [m] | CARLA [m] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| R-R-R | **137.8** | 2.24 | 17.8 | 17.2 | 0.85 | 0.86 |
| R-L-R | 171.2 | 2.70 | 17.8 | 17.4 | 0.63 | 0.62 |
| R-R-L | 291.2 | 3.46 | 17.8 | 17.5 | 0.64 | 0.64 |
| L-R-R | 318.1 | 3.87 | 11.4 | 11.0 | 0.80 | 0.80 |
| R-L-L | 324.7 | 3.46 | 17.8 | 17.4 | 0.63 | 0.62 |
| L-L-R | 352.0 | 3.87 | 11.4 | 10.9 | 0.63 | 0.63 |
| L-R-L | 471.6 | 3.87 | 12.0 | 11.8 | 0.64 | 0.64 |
| L-L-L | 505.5 | 3.87 | 11.5 | 11.7 | 0.63 | 0.63 |

**Predictions 2 and 4 hold.** The worst choice costs 3.7x as much as the best—an even wider spread than the 2.9x on the original road. Yet all eight drove through safely, differing in clearance by only 24 cm. **From the driving outcome alone, it is hard to tell which choice was better.** Cost measures not safety, but how far and how sharply the car had to swerve.

### 4.3 Always picking the smaller deviation

The second construction zone's center is 0.2 m to the left of lane center, so looking at that zone alone makes passing on the right the smaller deviation. We moved the parked cars progressively closer and recomputed the cost.

| Spacing: Construction Zone to Parked Car [m] | R-R-R (Always Smaller Deviation) | R-L-R |
| ---: | ---: | ---: |
| 20 | **137.8** | 171.2 |
| 15.5 | **154.9** | 169.4 |
| 15 | **163.9** | 169.4 |
| 14.5 | 177.7 | **169.3** |
| 14 | 199.4 | **169.3** |
| 13.5 | 245.1 | **169.2** |
| 13 | Infeasible | **169.2** |

**Prediction 3 was half right.** The ranking does flip, but between 14.5 and 15 m rather than at 15.5 m. Because the planner and road are identical and only the bounding boxes differed, our rough box-size estimate caused the offset. After driving 15.5 m first and discovering this, we added 14 m. Both paths at 14 m drove as planned (max lateral errors 16.9 and 17.6 cm; min clearances 0.65 and 0.84 m).

The reason is visible at the bottom of the figure. To pass the construction zone on the right, the car must first dodge a parked car on the left. When the two are close, the car weaves sharply left, right, and left again; passing on the left clears them all in one smooth sweep. At 13 m the right-side corridor vanishes entirely, which the per-obstacle greedy rule cannot know until it tries to enter.

### 4.4 Computation time

Measured on a long lane of Town04 by varying only the horizon length.

| Number of Points | Unobstructed [ms] | Parked Car Every 50 m [ms] |
| ---: | ---: | ---: |
| 200 | 14.5 | 13.5 |
| 400 | 16.7 | 15.8 |
| 800 | 16.2 | 23.9 |
| 1600 | 23.5 | 37.1 |
| 3200 | 36.4 | 72.4 |

Matching the original conclusion, fixed overhead dominates for small point counts and runtime grows linearly afterward. Obstacles add extra cost at large point counts—reaching 2x at 3,200 points. Because the machine was shared with multiple simulators, absolute times are higher than in the original experiment (6.9–19.8 ms) and should not be compared directly.

## 5. Why It Changed

- **All conclusions hold.** We pinned down the exact spacing where the greedy rule fails, confirming the caveat noted in the original doc.
- **The curvature approximation drifts slightly on curved roads.** [Eq. (1) of the original doc](../../../03_planning/05_path_optimization/README.en.md#3-derivation) approximates $\kappa \approx \kappa_r + d''$. Computing the planned path's exact curvature differs from this approximation by up to 0.011 1/m—minor here since peak curvature is 0.091 1/m.

## 6. Limitations

- **Construction zones and cars are static**: There is no oncoming traffic either; when dodging left, the car uses an adjacent same-direction lane.
- **Exact positions and sizes**: In practice these come from [LiDAR](../../06_prediction/01_imm/README.en.md), and as Section 4.3 showed, rough box estimates can flip the optimal passing side.
- **All 8 combinations were solved**: With more obstacles, the number of combinations doubles with each obstacle.
- **One drive per choice**: Because CARLA matched the model within 1 cm of lateral error, runs were not repeated.
