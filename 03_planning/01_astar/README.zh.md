<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# A\*

> **一句话总结**：将已走过的距离与剩余距离的估计值相加，优先扩展最有希望的栅格单元。
>
> **名称由来**：A\* = A-star。星号表示最优性
>
> **缩写**：RRT（Rapidly-exploring Random Tree，快速扩展随机树） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：无 · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/01_astar/run.py`
>
> **在线体验**：[在浏览器中调参的交互式演示](https://j0hoon.github.io/autonomous-driving-lab/astar/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/01_astar/README.md)

![A\* 搜索](../../assets/figures/astar_search.svg)

## 1. 直觉

把地图划分为栅格后，寻路就变成了“接下来查看哪一个单元”的问题。Dijkstra 从起点附近出发向所有方向均匀扩散，而 A\* 在此基础上加上到终点的剩余距离估计，从而优先朝目标方向搜索。

估计值可能不准确。因此核心问题是：**如何估计剩余距离，才能既搜得快又不错过最短路径？**

![动态示例](results/animation.gif)

三种搜索以相同的速度检查栅格单元。启发函数越大，越早到达终点，但路径会略微变长。

## 2. 问题定义

- **输入**：障碍物地图、起点、终点
- **输出**：无碰撞的最短栅格路径
- **假设**：障碍物静止，车辆视作质点，且可立即向任意方向转向

车辆尺寸通过在地图上将障碍物外扩 2 m 来等效反映。

| 符号 | 含义 |
| --- | --- |
| $n$ | 栅格单元（节点） |
| $g(n)$ | 从起点到 $n$ 的已累计代价 |
| $h(n)$ | 从 $n$ 到终点的剩余代价估计值（启发函数） |
| $h^\ast(n)$ | 真实剩余代价 |
| $w$ | 启发函数的权重 |
| $\varphi$ | 相对栅格坐标轴测得的目标方向角 |

## 3. 公式推导

**第 1 步：确定扩展优先级。** 每次从下面取值最小的单元开始扩展：

$$
f(n) = g(n) + w h(n) \qquad (1)
$$

当 $h = 0$ 时为 Dijkstra， $w = 1$ 时为 A\*， $w > 1$ 时为加权 A\*（Weighted A\*）。

**第 2 步：找出最优性条件。** 若估计值不超过真实代价，则称该启发函数是可采纳的（admissible）：

$$
h(n) \le h^\ast(n) \qquad (2)
$$

当 $w = 1$ 时，代价为 $C^\ast$ 的最优路径上始终存在至少一个尚未扩展的单元 $n$，且该单元满足 $f(n) \le g(n) + h^\ast(n) = C^\ast$。因此，任何代价大于 $C^\ast$ 的终点路径都不可能比该单元更早被选中。

**第 3 步：推导加权的代价上界。** 同理，若 $w \ge 1$，则有 $f(n) \le g(n) + w h^\ast(n) \le w C^\ast$，因此所求得路径的代价 $C$ 不会超过：

$$
C \le w C^\ast \qquad (3)
$$

**第 4 步：构造适用于八连通栅格的估计值。** 在无障碍物时，八连通栅格上的实际最短距离称为八角距离（octile distance）：

$$
h_{oct} = \max(|\Delta x|, |\Delta y|) + (\sqrt{2} - 1)\min(|\Delta x|, |\Delta y|) \qquad (4)
$$

它始终大于等于欧氏直线距离，且不超过真实代价，因此是更紧凑的估计。

在实现中，已经扩展过的单元不会再次打开。由于欧氏距离和八角距离在相邻单元之间的减小量都不超过两单元间的移动代价（即满足一致性，consistent），上述结论依然成立。

## 4. 分析与预测

栅格路径只能沿有限个固定方向移动。若沿方向 $\varphi$ $(0 \le \varphi \le 45^\circ)$ 行进单位距离 1，则 $\Delta x = \cos\varphi$、 $\Delta y = \sin\varphi$，因此相对直线距离的长度比值为：

$$
\rho_4 = \cos\varphi + \sin\varphi, \qquad \rho_8 = \cos\varphi + (\sqrt{2} - 1)\sin\varphi \qquad (5)
$$

在八方向移动中，当 $\varphi = 22.5^\circ$ 时取得最大值 1.082。注意，该式中**不包含栅格尺寸**。

> **预测**
> 1. 估计越精确，扩展的单元越少；所有满足 $w = 1$ 的可采纳启发函数得到的路径代价完全相同。
> 2. 加权 A\* 的路径代价不超过最优代价的 $w$ 倍。
> 3. 即使将栅格划分得更细，路径仍可能比直线长出最多 8.2%。

## 5. 代码实现

[astar.py](astar.py) 的核心是一个优先队列。

```python
new = cost[node] + length
if new < cost.get((i, j), np.inf) - 1e-12:
    cost[i, j], parent[i, j] = new, node
    count -= 1
    heapq.heappush(queue, (new + weight * heuristic(goal[0] - i, goal[1] - j), count, (i, j)))   # 式 (1)
```

通过递减 `count` 入队，可以在 $f$ 值相同时优先弹出最近加入的单元。只有当对角方向两侧的相邻正交单元均空闲时才允许斜向移动，以防止切角穿墙。

地图与碰撞检测位于 [adlab/world.py](../../adlab/world.py)，由本章中的各个规划器共用。

## 6. 实验

**条件**：60 m × 40 m 空间内含 2 堵墙，栅格分辨率 0.5 m，八连通移动。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 启发函数决定搜索开销

![启发函数对比](results/heuristics.png)

浅蓝色区域表示已扩展的栅格单元。

| 启发函数 | 扩展单元数 | 相对最优代价之比 | 理论上界 $w$ |
| --- | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 6906 | 1.000 | 1 |
| Euclidean | 4611 | 1.000 | 1 |
| Octile | 4464 | 1.000 | 1 |
| Octile, $w = 1.5$ | 3726 | 1.019 | 1.5 |
| Octile, $w = 3$ | 1555 | 1.032 | 3 |
| Octile, $w = 10$ | 1203 | 1.170 | 10 |

预测 1 和预测 2 均得到验证。实际代价损失远小于理论上界：当 $w = 3$ 时，搜索量降至约 1/3，而路径长度仅增加了 3.2%。

不同可采纳启发函数之间的差异很小。因为在有墙壁阻挡的地图中，无论是欧氏距离还是八角距离都**无法感知墙体的存在**。

### 6.2 加密栅格也无法消除的误差

![不同方向的路径长度](results/directions.png)

无障碍物空间中向方向 $22.6^\circ$ 的目标规划的结果如下。

| 栅格尺寸 [m] | 预测比值 | 实测比值 | Dijkstra 扩展单元数 |
| ---: | ---: | ---: | ---: |
| 2 | 1.0824 | 1.0824 | 589 |
| 1 | 1.0824 | 1.0824 | 2297 |
| 0.5 | 1.0824 | 1.0824 | 9073 |
| 0.25 | 1.0824 | 1.0824 | 36067 |

预测 3 同样成立。将栅格边长减半会使计算量增加 4 倍，而路径长度毫无变化。问题不在于分辨率，而在于**允许移动的方向数量**。

**小结**：启发函数决定搜索速度，移动方向集合决定路径质量。

## 7. 局限性

- **车辆无法直接跟踪**：路径会在 $45^\circ$ 或 $90^\circ$ 处急转弯。[Hybrid A\*](../02_hybrid_astar/README.zh.md) 解决了这一问题。
- **高维空间下效率急剧下降**：栅格单元数量随维度呈指数级增长。[RRT\*](../03_rrt_star/README.zh.md) 采用采样而非栅格划分。
- **地图变化时需从头重算**：诸如 D\* Lite 等方法仅对发生变化的部分进行增量重规划。

## 8. 思考题

1. 如果在八连通栅格中使用曼哈顿距离 $|\Delta x| + |\Delta y|$ 作为启发函数，会发生什么？

<details><summary>答案</summary>

斜向走一格的真实代价为 $\sqrt{2}$，而曼哈顿距离的估计值为 2，违反了式 (2)。因此可能会错过最优路径。由于该估计值不会超过真实代价的 $\sqrt{2}$ 倍，最终路径长度最多为最优路径的 $\sqrt{2}$ 倍。

</details>

2. 如果 $h = h^\ast$，A\* 会扩展多少个单元？

<details><summary>答案</summary>

如果最短路径唯一，则只会扩展该最短路径上的单元，因为其余所有单元的 $f$ 值都严格大于 $C^\ast$。构造完美启发函数等价于预先求解整个问题。

</details>

## 参考文献

**论文**

1. P. E. Hart, N. J. Nilsson, B. Raphael, [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136), IEEE Transactions on Systems Science and Cybernetics, 1968<br>A\* 算法的奠基之作，提出了最优性条件并给出证明。
2. E. W. Dijkstra, [A Note on Two Problems in Connexion with Graphs](https://doi.org/10.1007/BF01386390), Numerische Mathematik, 1959<br>启发函数为零时的基准算法。
3. R. Dechter, J. Pearl, [Generalized Best-First Search Strategies and the Optimality of A\*](https://doi.org/10.1145/3828.3830), Journal of the ACM, 1985<br>阐明启发函数如何决定搜索所访问的节点数量。

**延伸阅读**

- [PathPlanning](https://github.com/zhm-real/PathPlanning)：基于搜索的路径规划算法实现合集
