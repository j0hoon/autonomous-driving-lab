<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# A\*: CARLA Experiments

> **One-Line Summary**: Even in a parking lot, the heuristic only changes search effort (42% of Dijkstra) without changing path length. However, when a car follows that path, it drifts 1.4–1.9 m outward at corners and crashes into parked cars or the fence. On city streets, search must run on a lane graph instead of a grid, and the car can follow that path within 13 cm of lateral error.
>
> **Abbreviations**: A\* = A-star, named with an asterisk to denote optimality · CARLA (Car Learning to Act, an autonomous driving simulator) · RMS (Root Mean Square)
>
> **Original Doc**: [A\*](../../../03_planning/01_astar/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/03_planning/01_astar/run.py --port 2000` (~2 min). Use `--replot` without a server

![CARLA view](results/carla.gif)

Left: in a parking lot (Town04), the car follows a grid A\* path (thick white line) and gets caught on the fence at the last corner. Right: the car drives a path found on the Town05 lane graph. Recorded with [film_drives.py](film_drives.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Differ in CARLA |
| --- | --- | --- |
| A tighter estimate expands fewer cells while keeping the same cost | Octile is 65% of Dijkstra | Instead of 2 walls, 50 cars are lined up in double rows |
| Weighted A\* cost never exceeds $w$ times the optimum | 1.032x at $w = 3$ | Same formula, so it should hold |
| Grid error persists even on finer grids | Up to 1.082x in free space | Aisles are aligned with the grid axes |
| A car cannot follow a grid path | Max lateral error 1.92 m, collision | The car is longer and physically stops on impact |

City roads add one more thing: **roads have direction.** A grid does not know this. So we build a lane graph from CARLA's road map (`OpenDRIVE`) and run the same search on it.

## 2. Test Conditions

**Parking lot**: 42.5 m × 64.1 m inside the fence of Town04. We added CARLA passenger cars to the 14 cars already parked on the map to fill the bays. Back-to-back double rows of cars act as walls, with two bays left empty per row as gaps to pass through. The car starts in the west aisle and heads to the east aisle.

- **Map**: Uses CARLA's bounding boxes directly. Because all cars and fences are axis-aligned, they fit straight into [the original `World`](../../../adlab/world.py). There are 56 boxes. Out of 16,806 LiDAR points scanned from five locations, only 0.8% lie more than 20 cm away from a box
- **Search**: Same as the original—0.5 m grid, 8 directions, obstacles inflated by 2 m. Imports [astar.py](../../../03_planning/01_astar/astar.py) directly
- **Driving**: [Pure Pursuit](../../../02_control/02_pure_pursuit/README.en.md) at 3 m/s with a 3 m lookahead distance, matching [the original tracking experiment](../../../03_planning/02_hybrid_astar/README.en.md#63-can-the-vehicle-actually-follow-it)

**City**: All of Town05. Lanes are split into 5,053 nodes at 5 m intervals, connecting each node to the next forward node and to nodes 30 m ahead in adjacent lanes where lane changes are permitted. We solve 200 random start-goal pairs (excluding 13 pairs with no valid route). There are no other vehicles and traffic lights are fixed to green.

## 3. Predictions

1. The heuristic and weighting conclusions hold. The upper bound on cost is $w$.
2. Grid error can be computed with the original formula. The exact shortest path connecting obstacle corners is 64.26 m. Measuring each segment with the 8-direction distance $\max + (\sqrt{2} - 1)\min$ gives 65.91 m, or **1.026x**. Because the aisles align with the grid axes, this is smaller than the 1.082x in free space. By the original conclusion, this value should remain unchanged even as the grid gets finer.
3. This car's minimum turning radius is 5.20 m at the 30-degree planning steering angle. A grid path bends with radius 0. Pre-running with [the kinematic model](../02_hybrid_astar/slow_drive.py) predicts a max lateral error of 1.69 m and a collision.
4. On the lane graph, straight-line distance never exceeds the remaining road distance, so it is an admissible heuristic. Its cost should match Dijkstra.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 The heuristic determines search effort

![Parking lot search and driving](results/lot.png)

| Heuristic | Original: Cells vs. Dijkstra | Original: Cost | Predicted: Cost | CARLA: Expanded Cells | CARLA: vs. Dijkstra | CARLA: Cost |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 1.00 | 1.000 | 1 | 2873 | 1.00 | 1.000 |
| Euclidean | 0.67 | 1.000 | 1 | 1317 | 0.46 | 1.000 |
| Octile | 0.65 | 1.000 | 1 | 1211 | 0.42 | 1.000 |
| Octile, $w = 3$ | 0.23 | 1.032 | ≤ 3 | 428 | 0.15 | 1.000 |
| Octile, $w = 10$ | 0.17 | 1.170 | ≤ 10 | 350 | 0.12 | 1.004 |

**Prediction 1 holds.** The cost penalty of weighting is even smaller than in the original, only 0.4% even at $w = 10$. Since this is a single start-goal pair, weighting is not always free; in the city experiment (Section 4.4), paths get up to 50% longer.

### 4.2 Grid error

| Grid Size [m] | Predicted: vs. Shortest | CARLA Lot: vs. Shortest | Cells Expanded by Dijkstra |
| ---: | ---: | ---: | ---: |
| 1 | 1.026 | 1.078 | 756 |
| 0.5 | 1.026 | 1.053 | 2873 |
| 0.25 | 1.026 | 1.041 | 11243 |
| 0.125 | 1.026 | 1.032 | 44606 |

**Prediction 2 was only half right.** As the grid shrinks, the ratio approaches 1.026, but unlike the original experiment, coarser grids have noticeably larger error. The prediction assumes a path hugging the car corners tightly, but those corners do not sit on grid points. The original grid experiment had no obstacles, so this error was hidden. Thus there are two distinct errors: **the error from missing obstacle corners vanishes as the grid gets finer, while the error from having only eight headings remains.**

### 4.3 Can the car follow it?

| Obstacle Inflation [m] | Original: Lat. Error / Clearance [m] | Model: Max Lat. Error [m] | Model: Body Clearance [m] | CARLA: Max Lat. Error [m] | CARLA: Hit Object |
| ---: | ---: | ---: | ---: | ---: | --- |
| 1.2 | - | 1.76 | -0.82 | 1.83 | Parked car |
| 1.6 | - | 1.71 | -0.96 | 1.42 | Parked car |
| 2.0 | 1.92 / -0.10 | 1.69 | -1.30 | 1.90 | Fence |

**Prediction 3 holds.** All three runs collided, stopped, and failed to reach the goal. Because the model passes through obstacles, its overlap depth cannot be compared directly to CARLA. Even inflating obstacles by 2 m did not help. Just as the original document states, **a collision-free path and collision-free driving are different things.**

### 4.4 In the city, search the lanes

![Lane graph search](results/roads.png)

| Heuristic | Expanded Nodes (Median) | vs. Dijkstra (10–90%) | Max Cost Ratio | Upper Bound |
| --- | ---: | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 2387 | 1.00 | 1.000 | 1 |
| Straight-line distance | 790 | 0.42 (0.22–0.85) | 1.000 | 1 |
| Straight-line, $w = 1.5$ | 630 | 0.35 (0.13–0.79) | 1.111 | 1.5 |
| Straight-line, $w = 3$ | 490 | 0.31 (0.10–0.77) | 1.503 | 3 |

**Prediction 4 also holds.** Across all 200 pairs, the straight-line heuristic matched Dijkstra's cost.

What a grid does not know is direction. Routes respecting lane direction are 1.59x longer at the median than routes ignoring direction, and more than 10% longer in 77% of the 200 pairs. In the example figure, they are 263 m vs. 211 m—and 144 m of the 211 m shortcut is wrong-way driving.

We drove the 263 m route in CARLA at up to 8 m/s, slowing in curves to stay within 2 m/s² lateral acceleration. Lateral error was 3.6 cm RMS and 13 cm max, with no collisions, because lanes are shaped from the start for cars to drive on.

## 5. Why It Changed

**Is the controller to blame for the parking-lot crashes?** We varied speed and lookahead distance in the model.

| Speed [m/s] | Lookahead Distance [m] | Max Lateral Error [m] | Body Clearance [m] |
| ---: | ---: | ---: | ---: |
| 1 | 4 | 1.10 | -0.07 |
| 3 | 3 | 1.69 | -1.30 |
| 3 | 4 | 1.01 | -0.20 |

Driving slower or looking farther ahead still leaves a collision. A car turning with a radius of several meters around a zero-radius corner is forced off the path somewhere. What needs fixing is the planner, not the controller. In the exact same parking lot, the [Hybrid A\*](../02_hybrid_astar/README.en.md) path drives through without colliding.

## 6. Limitations

- **Only one start-goal pair in the parking lot**: Search effort ratios depend on the map and goal. The 10–90% spread in the city table shows how wide that range can be.
- **Exact map knowledge**: Bounding boxes come directly from the simulator. Real sensor-built maps have gaps and noise.
- **Lane cost is length only**: Traffic lights, congestion, and lane-change penalties are not included.
- **Direction-ignoring route**: As shown in the figure, it includes brief backtracking segments; it is only for comparison, not for driving.
