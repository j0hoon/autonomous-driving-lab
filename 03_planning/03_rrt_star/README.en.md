<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# RRT and RRT\*

> **One-line summary**: Grow a tree toward randomly sampled points, and in RRT\*, rewire nearby branches into shorter paths whenever a new point is added.
>
> **Name**: RRT = Rapidly-exploring Random Tree
>
> **Abbreviations**: CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [A\*](../01_astar/README.en.md) · **Run**: From the repository root, run `pip install -e .` then `python 03_planning/03_rrt_star/run.py` (approx. 1–3 min)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/rrt_star/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/03_planning/03_rrt_star/README.md)

![RRT\* rewiring](../../assets/figures/rrt_rewire.svg)

## 1. Intuition

A\* divides space exhaustively into a grid. As the dimension increases, the number of cells explodes. RRT abandons the grid, samples points at random, and extends the nearest branch slightly toward each sampled point. Branches expand rapidly into wide open free space.

However, there is no guarantee that the first path found is a good path. **Does the path keep improving as we keep adding samples?** This is where RRT and RRT\* diverge.

![Animated example](results/animation.gif)

Both trees are grown using the same random numbers. RRT stops improving once it finds an initial path, while RRT\* keeps shortening the path by rewiring its branches.

## 2. Problem Formulation

- **Inputs**: Obstacle map, start point, goal point, number of samples
- **Output**: Collision-free path
- **Assumptions**: Obstacles are static, the vehicle is a point mass, and any two points can be connected by a straight line

| Symbol | Meaning |
| --- | --- |
| $x_{rand}$ | Randomly sampled point |
| $x_{new}$ | New point added to the tree |
| $c(x)$ | Cost from the start point to $x$ along the tree |
| $\eta$ | Maximum extension step length (5 m) |
| $r_n$ | Neighbor search radius when the tree has $n$ points |
| $A$ | Area of free space |

## 3. Derivation

**Step 1. Extend the branch (RRT).** Move from the nearest point $x_{near}$ toward $x_{rand}$ by at most $\eta$.

$$
x_{new} = x_{near} + \min\left(1, \frac{\eta}{\lVert x_{rand} - x_{near} \rVert}\right)(x_{rand} - x_{near}) \qquad (1)
$$

RRT stops here. Once a parent is chosen, it never changes.

**Step 2. Choose the best parent (RRT\*).** Among neighbors within radius $r_n$ that can be connected without collision, pick the one with the lowest total cost as the parent.

$$
c(x_{new}) = \min_{x \in X_{near}} \left( c(x) + \lVert x_{new} - x \rVert \right) \qquad (2)
$$

**Step 3. Rewire the neighborhood (RRT\*).** Conversely, for any neighbor whose cost becomes lower by passing through $x_{new}$, change its parent to $x_{new}$.

$$
c(x_{new}) + \lVert x - x_{new} \rVert < c(x) \qquad (3)
$$

**Step 4. Set the neighborhood radius.** Shrink the radius as the number of points grows to keep computation bounded, while not shrinking it so fast that good connections are missed. In 2D, the radius that guarantees optimality is as follows (Karaman and Frazzoli, 2011).

$$
r_n = \min\left(\eta, \gamma\sqrt{\frac{\ln n}{n}}\right), \qquad \gamma > 2\sqrt{\frac{3}{2}}\sqrt{\frac{A}{\pi}} \qquad (4)
$$

The expected number of points inside this radius scales as $\ln n$, so the number of neighbors checked per step grows slowly even as more samples are added.

## 4. Analysis and Predictions

**RRT**: Once a branch reaches the goal, its parent never changes. The space where a shorter branch should go is already occupied by another branch. It is proven that RRT converges to a suboptimal solution with probability 1.

**RRT\***: As the number of samples goes to infinity, the solution converges to the shortest path.

**Narrow passage**: To pass through a corridor of width $w$, a sample must land inside it. Since the probability is proportional to the corridor's area, i.e., $w$, the required number of samples is roughly

$$
N \propto \frac{1}{w} \qquad (5)
$$

> **Predictions**
> 1. RRT's path length stays longer than the optimum even as the number of samples increases.
> 2. RRT\*'s path length approaches the optimum.
> 3. Halving the passage width roughly doubles the required number of samples.

## 5. Implementation

Both methods live in a single function in [rrt_star.py](rrt_star.py), controlled by the `star` flag. The additional logic for RRT\* is shown below.

```python
radius = min(STEP, gamma * np.sqrt(np.log(count + 1) / (count + 1)))                  # Eq. (4)
candidate = near[np.argmin(cost[near] + gap[near])]                                   # Eq. (2)
...
shorter = cost[index] + gap[other]
if shorter < cost[other] - 1e-9:                                                      # Eq. (3)
    parent[other] = index
    _shift(cost, children, other, shorter - cost[other])
```

Changing a node's parent alters the cost of every descendant branch below it. `_shift` propagates this change downward. Without this update, stale larger costs remain and lead to wrong rewiring decisions.

The exact shortest-path baseline is computed with `shortest_path`. Because the shortest path among polygonal box obstacles only bends at box corners, it can be found on the visibility graph connecting those corners.

## 6. Experiments

**Setup**: Same map as [A\*](../01_astar/README.en.md) (obstacles inflated by 2 m), $\eta$ = 5 m, 5% goal-biasing probability, 15 seeds. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Does Increasing Samples Improve the Path?

![Convergence](results/convergence.png)

The shortest path length is 83.35 m. Values are medians of the ratio relative to the shortest path.

| Method | 500 samples | 1000 | 2000 | 3000 |
| --- | ---: | ---: | ---: | ---: |
| RRT | 1.439 | 1.439 | 1.439 | 1.439 |
| RRT\* | 1.108 | 1.043 | 1.025 | 1.019 |

Predictions 1 and 2 hold. Even with 6× more samples, RRT's median remains stuck at 44% longer than optimal. With the same samples, RRT\* reduces the gap down to 1.9%.

RRT\*'s result is shorter than A\* on the same map. A\* produces an 87.91 m path, which is 5.5% longer than the shortest path, because it is constrained to grid directions.

### 6.2 Narrow Passage

![Narrow passage](results/passage.png)

A gap was opened in the middle of a 4 m-thick wall, and we measured the number of samples needed to find the first path using RRT across 40 seeds.

| Passage width [m] | Samples (median) | 90th percentile |
| ---: | ---: | ---: |
| 8 | 49 | 161 |
| 4 | 62 | 309 |
| 2 | 190 | 954 |
| 1 | 758 | 4258 |
| 0.5 | 2286 | 16826 |

**Prediction 3 got the direction right, but the magnitude wrong.** The log-log slope is -1.47 rather than -1, and at narrow widths, halving the width increases samples by 3–4×. Equation (5) assumed it is enough to place a single sample inside the passage. In reality, the **line segment** extending toward that sample must also clear the walls, and as the passage narrows, the range of valid approach angles shrinks as well. Combining both constraints likely steepens the slope beyond -1.

Variance is a problem alongside average performance. At a width of 0.5 m, one out of ten runs required over 16,000 samples.

**Summary**: RRT\*'s rewiring turns "found a path" into "keeps getting better." However, it does not improve the ability to find narrow passages.

## 7. Limitations

- **Non-deterministic output**: Different paths can emerge under identical conditions, making verification difficult for on-road driving.
- **Optimality only in the limit**: There is no quality guarantee within a fixed time budget.
- **Ignores vehicle turning constraints**: Replacing straight segments with Dubins curves addresses this; `dubins.py` in [Hybrid A\*](../02_hybrid_astar/README.en.md) provides the building block.

## 8. Check Questions

1. What happens if the goal-biasing probability is raised from 5% to 100%?

<details><summary>Answer</summary>

The tree extends strictly toward the goal and gets stuck as soon as it hits a wall. Random samples are what allow the tree to discover detours around obstacles.

</details>

2. In Equation (4), what happens to optimality if the radius is kept fixed at $\eta$ instead of shrinking?

<details><summary>Answer</summary>

Optimality is still preserved. However, the number of points inside the radius grows proportionally to $n$, making each new point insertion progressively slower.

</details>

## References

**Papers**

1. S. M. LaValle, [Rapidly-Exploring Random Trees: A New Tool for Path Planning](https://lavalle.pl/papers/Lav98c.pdf), TR 98-11, Iowa State University, 1998<br>The original RRT paper.
2. S. Karaman, E. Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://doi.org/10.1177/0278364911406761), International Journal of Robotics Research, 2011 ([Open access](https://arxiv.org/abs/1105.1186))<br>Proves that RRT does not converge to the optimum while RRT\* does.
3. Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J. P. How, G. Fiore, [Real-Time Motion Planning With Applications to Autonomous Urban Driving](https://doi.org/10.1109/TCST.2008.2012116), IEEE Transactions on Control Systems Technology, 2009<br>An application of RRT to real-world urban autonomous driving.

**Further Reading**

- [PathPlanning](https://github.com/zhm-real/PathPlanning): Collection of sampling-based planner implementations
