<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# RRT 与 RRT\*

> **一句话总结**：向随机采样的点生长搜索树；在 RRT\* 中，每当加入新节点时，将周围分支重新连接为更短的路径。
>
> **名称释义**：RRT = Rapidly-exploring Random Tree，快速扩展随机树
>
> **缩写**：CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **先修阅读**：[A\*](../01_astar/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/03_rrt_star/run.py`（约 1–3 分钟）
>
> **动手体验**：[可在浏览器中调参的交互式演示](https://j0hoon.github.io/autonomous-driving-lab/rrt_star/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/03_rrt_star/README.md)

![RRT\* 重布线](../../assets/figures/rrt_rewire.svg)

## 1. 直觉

A\* 将空间无遗漏地划分为网格。当维度升高时，网格单元数量会急剧膨胀。RRT 舍弃了网格，通过随机采样点，将距离最近的树枝向采样点推进一小步，从而使分支迅速向开阔的自由空间扩展。

然而，最先找到的路径未必是一条好路径。**持续增加采样点数，路径质量是否也会不断变好？** 这正是 RRT 与 RRT\* 分道扬镳的地方。

![动态示例](results/animation.gif)

使用相同的随机数序列同时生长两棵树。RRT 在找到第一条路径后便停滞不前，而 RRT\* 会通过重连树枝不断缩短路径。

## 2. 问题定义

- **输入**：障碍物地图、起点、终点、采样点数
- **输出**：无碰撞路径
- **假设**：障碍物静止，车辆视作质点，任意两点之间可以用直线段连接

| 符号 | 含义 |
| --- | --- |
| $x_{rand}$ | 随机采样的点 |
| $x_{new}$ | 新加入树中的节点 |
| $c(x)$ | 从起点沿树枝到达 $x$ 的代价 |
| $\eta$ | 单步最大扩展步长（5 m） |
| $r_n$ | 树中有 $n$ 个节点时的邻域搜索半径 |
| $A$ | 自由空间的面积 |

## 3. 公式推导

**第 1 步：扩展分支（RRT）。** 从最近节点 $x_{near}$ 出发，向 $x_{rand}$ 方向前进最多 $\eta$ 的距离。

$$
x_{new} = x_{near} + \min\left(1, \frac{\eta}{\lVert x_{rand} - x_{near} \rVert}\right)(x_{rand} - x_{near}) \qquad (1)
$$

RRT 到此为止。父节点一旦确定便不再改变。

**第 2 步：选择最优父节点（RRT\*）。** 在半径 $r_n$ 内的邻域节点中，选出能够无碰撞连接且总代价最小的节点作为父节点。

$$
c(x_{new}) = \min_{x \in X_{near}} \left( c(x) + \lVert x_{new} - x \rVert \right) \qquad (2)
$$

**第 3 步：重连周围节点（RRT\*）。** 反过来，如果经由 $x_{new}$ 到达某个邻域节点的路径更短，就将该邻域节点的父节点改设为 $x_{new}$。

$$
c(x_{new}) + \lVert x - x_{new} \rVert < c(x) \qquad (3)
$$

**第 4 步：确定邻域半径。** 随着节点增多，需要缩小半径以控制计算量，但缩得太快又会错过更优连接。在二维空间中保证渐近最优性的半径如下（Karaman 和 Frazzoli，2011）。

$$
r_n = \min\left(\eta, \gamma\sqrt{\frac{\ln n}{n}}\right), \qquad \gamma > 2\sqrt{\frac{3}{2}}\sqrt{\frac{A}{\pi}} \qquad (4)
$$

落在该半径内的平均节点数与 $\ln n$ 成正比，因此即使采样数增加，单步需要检查的邻居数量也只会缓慢增长。

## 4. 分析与预测

**RRT**：一旦通往目标的分支形成，其父节点就不会再改变。原本可以让更短分支通过的位置已经被其他分支占据。已有理论证明，RRT 收敛到非最优解的概率为 1。

**RRT\***：当采样点数趋于无穷时，路径会收敛到最短路径。

**狭窄通道**：要穿过宽度为 $w$ 的通道，需要采样点落入通道内部。由于落入通道的概率与通道面积（即 $w$）成正比，所需采样点数大致满足

$$
N \propto \frac{1}{w} \qquad (5)
$$

> **预测**
> 1. 即使增加采样点数，RRT 的路径长度仍会停留在高于最优值的水平。
> 2. RRT\* 的路径长度会逐渐逼近最优值。
> 3. 通道宽度减半时，所需的采样点数大约翻倍。

## 5. 实现

两种算法共用 [rrt_star.py](rrt_star.py) 中的同一个函数，由参数 `star` 区分。RRT\* 新增的部分如下：

```python
radius = min(STEP, gamma * np.sqrt(np.log(count + 1) / (count + 1)))                  # 式 (4)
candidate = near[np.argmin(cost[near] + gap[near])]                                   # 式 (2)
...
shorter = cost[index] + gap[other]
if shorter < cost[other] - 1e-9:                                                      # 式 (3)
    parent[other] = index
    _shift(cost, children, other, shorter - cost[other])
```

更改父节点会连带改变其子树中所有分支的代价。`_shift` 负责将这一变化向下传播。若省略这一步，节点中会残留偏大的旧代价，从而导致后续重连判断出错。

用于对比的精确最短距离由 `shortest_path` 计算。在矩形障碍物之间，最短路径只会在矩形顶点处转折，因此只需在顶点相互连接的图上搜索即可求得。

## 6. 实验

**条件**：与 [A\*](../01_astar/README.zh.md) 相同的地图（障碍物外扩 2 m）， $\eta$ = 5 m，以 5% 的概率直接朝目标采样，共 15 个随机种子。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 增加采样点数是否会改善路径

![收敛曲线](results/convergence.png)

最短路径长度为 83.35 m。表中数值为相对于最短路径比值的中位数。

| 方法 | 500 采样 | 1000 | 2000 | 3000 |
| --- | ---: | ---: | ---: | ---: |
| RRT | 1.439 | 1.439 | 1.439 | 1.439 |
| RRT\* | 1.108 | 1.043 | 1.025 | 1.019 |

预测 1 和预测 2 得到了验证。即便将采样数提高到 6 倍，RRT 的中位数依然停留在比最短路径长 44% 的位置；而 RRT\* 在相同采样数下将差距缩小到了 1.9%。

同一地图上，RRT\* 的结果也比 A\* 更短。由于受到网格方向限制，A\* 的路径长为 87.91 m，比最短路径长 5.5%。

### 6.2 狭窄通道

![狭窄通道](results/passage.png)

在厚度为 4 m 的墙体中央留出缺口，统计使用 RRT 找到第一条路径所需的采样点数，共测试 40 个随机种子。

| 通道宽度 [m] | 采样点数（中位数） | 第 90 百分位数 |
| ---: | ---: | ---: |
| 8 | 49 | 161 |
| 4 | 62 | 309 |
| 2 | 190 | 954 |
| 1 | 758 | 4258 |
| 0.5 | 2286 | 16826 |

**预测 3 只说对了方向，幅度并不准确。** 双对数坐标下的斜率并不是 -1，而是 -1.47；在通道较窄的一侧，宽度减半时采样点数增加了 3 到 4 倍。式 (5) 只考虑了需要在通道内采样到一个点，但实际上向该点延伸的**线段也必须**不碰到墙壁，而通道越窄，能够顺利穿过的方向角度范围也随之收窄。这两个条件叠加，使得斜率比 -1 更陡峭。

除了平均性能外，波动幅度也是一大问题。在 0.5 m 宽度下，每十次运行中就有一次需要超过 16,000 个采样点。

**小结**：RRT\* 的重布线把“找到一条路径”变成了“路径不断变好”，但它并没有提升寻找狭窄通道的能力。

## 7. 局限性

- **结果不具确定性**：在相同条件下每次运行也可能得到不同路径，这给道路行驶中的验证带来困难。
- **仅在无穷采样下保证最优**：在有限时间预算内无法保证路径质量。
- **未考虑车辆转向约束**：将直线段替换为 Dubins 曲线即可解决这一问题，[Hybrid A\*](../02_hybrid_astar/README.zh.md) 中的 `dubins.py` 正是现成的工具。

## 8. 思考题

1. 如果把直接朝目标采样的概率从 5% 提高到 100%，会发生什么？

<details><summary>答案</summary>

搜索树会一味朝着目标方向延伸，一旦被墙壁挡住就无法继续前进。随机采样的作用正是帮助搜索树发现绕过障碍物的路径。

</details>

2. 如果在式 (4) 中不缩小半径，而是固定为 $\eta$，最优性会怎样？

<details><summary>答案</summary>

最优性依然成立。但半径内的节点数会随 $n$ 成正比增长，导致每加入一个新节点时计算都会变得越来越慢。

</details>

## 参考资料

**论文**

1. S. M. LaValle, [Rapidly-Exploring Random Trees: A New Tool for Path Planning](https://lavalle.pl/papers/Lav98c.pdf), TR 98-11, Iowa State University, 1998<br>RRT 的原始论文。
2. S. Karaman, E. Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://doi.org/10.1177/0278364911406761), International Journal of Robotics Research, 2011 ([免费公开版](https://arxiv.org/abs/1105.1186))<br>分析证明 RRT 不会收敛到最优解，而 RRT\* 可以。
3. Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J. P. How, G. Fiore, [Real-Time Motion Planning With Applications to Autonomous Urban Driving](https://doi.org/10.1109/TCST.2008.2012116), IEEE Transactions on Control Systems Technology, 2009<br>将 RRT 应用于实际城市道路自动驾驶的案例。

**延伸阅读**

- [PathPlanning](https://github.com/zhm-real/PathPlanning)：基于采样的路径规划器实现合集
