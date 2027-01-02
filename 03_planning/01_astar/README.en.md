<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# A\*

> **One-Line Summary**: Add the distance traveled so far and an estimate of the remaining distance, then explore the most promising cell first.
>
> **Name Origin**: A\* = A-star. The asterisk denotes optimality.
>
> **Abbreviations**: RRT (Rapidly-exploring Random Tree) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: None · **Run**: `pip install -e .` at the repository root, then `python 03_planning/01_astar/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/astar/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/01_astar/README.md)

![A\* Search](../../assets/figures/astar_search.svg)

## 1. Intuition

Once a map is divided into a grid, pathfinding becomes the question of "which cell to inspect next." Dijkstra expands outward in all directions starting from the cells closest to the start. A\* adds an estimate of the remaining distance to the goal so it looks toward the goal first.

Estimates can be wrong. Thus, the key question is: **how should we estimate the remaining distance so the search is fast without missing the shortest path?**

![Animated example](results/animation.gif)

All three searches inspect cells at the same rate. A larger heuristic reaches the goal sooner, at the cost of a slightly longer path.

## 2. Problem Definition

- **Input**: Obstacle map, start point, goal point
- **Output**: Shortest collision-free grid path
- **Assumptions**: Obstacles are static, the vehicle is a point, and it can turn immediately in any direction

The vehicle's footprint is accounted for by inflating obstacles by 2 m.

| Symbol | Meaning |
| --- | --- |
| $n$ | Grid cell (node) |
| $g(n)$ | Cost incurred from the start to $n$ |
| $h(n)$ | Estimated remaining cost from $n$ to the goal (heuristic) |
| $h^\ast(n)$ | True remaining cost |
| $w$ | Weight of the heuristic |
| $\varphi$ | Direction of the goal measured from the grid axis |

## 3. Derivation

**Step 1. Define the priority.** Expand the cell with the smallest value of:

$$
f(n) = g(n) + w h(n) \qquad (1)
$$

Setting $h = 0$ yields Dijkstra, $w = 1$ yields A\*, and $w > 1$ yields Weighted A\*.

**Step 2. Find the condition for optimality.** An estimate that never exceeds the true cost is called admissible:

$$
h(n) \le h^\ast(n) \qquad (2)
$$

When $w = 1$, there is always at least one unexpanded cell $n$ along an optimal path of cost $C^\ast$, and that cell satisfies $f(n) \le g(n) + h^\ast(n) = C^\ast$. Therefore, no goal path with cost greater than $C^\ast$ can be selected before that cell.

**Step 3. Bound the cost of weighting.** By the same reasoning, if $w \ge 1$, then $f(n) \le g(n) + w h^\ast(n) \le w C^\ast$, so the cost $C$ of the path found never exceeds:

$$
C \le w C^\ast \qquad (3)
$$

**Step 4. Construct an estimate tailored to an 8-connected grid.** Without obstacles, the exact distance traveled on an 8-connected grid is the octile distance:

$$
h_{oct} = \max(|\Delta x|, |\Delta y|) + (\sqrt{2} - 1)\min(|\Delta x|, |\Delta y|) \qquad (4)
$$

Because it is always greater than or equal to the straight-line (Euclidean) distance while never exceeding the true cost, it provides a tighter estimate.

In implementation, a cell is never reopened once expanded. Since Euclidean and octile distances never decrease between neighboring cells by more than the step cost between them (consistency), this property preserves the conclusions above.

## 4. Analysis and Predictions

A grid path can only move along fixed directions. To travel a unit distance in direction $\varphi$ $(0 \le \varphi \le 45^\circ)$, we have $\Delta x = \cos\varphi$ and $\Delta y = \sin\varphi$, so the length ratio relative to a straight line is:

$$
\rho_4 = \cos\varphi + \sin\varphi, \qquad \rho_8 = \cos\varphi + (\sqrt{2} - 1)\sin\varphi \qquad (5)
$$

For 8-directional motion, the maximum is 1.082 at $\varphi = 22.5^\circ$. Notice that **the grid size does not appear** in this expression.

> **Predictions**
> 1. More accurate estimates expand fewer cells, and all admissible heuristics with $w = 1$ produce the exact same path cost.
> 2. The path cost of Weighted A\* never exceeds $w$ times the optimal cost.
> 3. Even as the grid becomes finer, the path remains up to 8.2% longer than a straight line.

## 5. Implementation

The core of [astar.py](astar.py) is a single priority queue.

```python
new = cost[node] + length
if new < cost.get((i, j), np.inf) - 1e-12:
    cost[i, j], parent[i, j] = new, node
    count -= 1
    heapq.heappush(queue, (new + weight * heuristic(goal[0] - i, goal[1] - j), count, (i, j)))   # Eq. (1)
```

Decrementing `count` breaks ties in $f$ in favor of the most recently inserted cell. Diagonal moves are permitted only when both adjacent cardinal cells are free, preventing corner cutting.

The map and collision checking live in [adlab/world.py](../../adlab/world.py) and are shared with the other planners in this chapter.

## 6. Experiments

**Setup**: 60 m × 40 m space with 2 walls, 0.5 m grid resolution, 8-connected motion. Full tables are in [results/tables.md](results/tables.md).

### 6.1 The heuristic determines search effort

![Heuristics](results/heuristics.png)

Light blue shows expanded cells.

| Heuristic | Expanded Cells | Cost Ratio to Optimal | Upper Bound $w$ |
| --- | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 6906 | 1.000 | 1 |
| Euclidean | 4611 | 1.000 | 1 |
| Octile | 4464 | 1.000 | 1 |
| Octile, $w = 1.5$ | 3726 | 1.019 | 1.5 |
| Octile, $w = 3$ | 1555 | 1.032 | 3 |
| Octile, $w = 10$ | 1203 | 1.170 | 10 |

Predictions 1 and 2 hold. The actual suboptimality is far smaller than the upper bound: with $w = 3$, search effort drops to roughly one-third while path length increases by only 3.2%.

The difference among admissible heuristics is small. On a map where walls block the way, neither Euclidean nor octile distance **knows about the walls**.

### 6.2 An error that finer grids cannot fix

![Path length by direction](results/directions.png)

Results from moving to a goal at angle $22.6^\circ$ in an obstacle-free space.

| Grid Size [m] | Predicted Ratio | Measured Ratio | Cells Expanded by Dijkstra |
| ---: | ---: | ---: | ---: |
| 2 | 1.0824 | 1.0824 | 589 |
| 1 | 1.0824 | 1.0824 | 2297 |
| 0.5 | 1.0824 | 1.0824 | 9073 |
| 0.25 | 1.0824 | 1.0824 | 36067 |

Prediction 3 also holds. Halving the cell size quadruples computation while leaving the path length unchanged. The bottleneck is not resolution, but **the number of allowed motion directions**.

**Summary**: The heuristic governs speed, while the set of motion directions governs path quality.

## 7. Limitations

- **Unfollowable by a real vehicle**: Paths bend sharply at $45^\circ$ or $90^\circ$. [Hybrid A\*](../02_hybrid_astar/README.en.md) addresses this problem.
- **Scales poorly with dimension**: The number of cells grows exponentially with dimensionality. [RRT\*](../03_rrt_star/README.en.md) uses sampling instead of a grid.
- **Replans from scratch when the map changes**: Methods such as D\* Lite recompute only the affected region.

## 8. Check Your Understanding

1. What happens if Manhattan distance $|\Delta x| + |\Delta y|$ is used as the heuristic on an 8-connected grid?

<details><summary>Answer</summary>

Taking one diagonal step has a true cost of $\sqrt{2}$, whereas Manhattan distance estimates it as 2, violating Eq. (2). It can therefore miss the shortest path. Since the estimate never exceeds $\sqrt{2}$ times the true cost, the path length is at most $\sqrt{2}$ times optimal.

</details>

2. How many cells does A\* expand if $h = h^\ast$?

<details><summary>Answer</summary>

If the shortest path is unique, it expands only the cells along that path, because any other cell has $f$ strictly greater than $C^\ast$. Designing a perfect heuristic is equivalent to solving the problem in advance.

</details>

## References

**Papers**

1. P. E. Hart, N. J. Nilsson, B. Raphael, [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136), IEEE Transactions on Systems Science and Cybernetics, 1968<br>The original A\* paper: optimality conditions and proof.
2. E. W. Dijkstra, [A Note on Two Problems in Connexion with Graphs](https://doi.org/10.1007/BF01386390), Numerische Mathematik, 1959<br>The baseline algorithm when the heuristic is zero.
3. R. Dechter, J. Pearl, [Generalized Best-First Search Strategies and the Optimality of A\*](https://doi.org/10.1145/3828.3830), Journal of the ACM, 1985<br>How the heuristic determines the number of nodes explored.

**Further Reading**

- [PathPlanning](https://github.com/zhm-real/PathPlanning): Collection of search-based planner implementations
