<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 基于优化的路径规划

> **一句话总结**：将路径表示为一系列点，通过 QP 在可通行范围内一次性求解最平滑的形状。
>
> **缩略语**：QP（Quadratic Programming，二次规划）· OSQP（Operator Splitting Quadratic Program，求解 QP 的开源库）· ST（Station-Time，沿路径的距离与时间） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[最小二乘与 QP](../../00_foundations/02_least_squares_qp/README.zh.md)、[Frenet Lattice 规划器](../04_frenet_lattice/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/05_path_optimization/run.py`
>
> **亲自尝试**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/path_optimization/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/05_path_optimization/README.md)

![走廊与路径](../../assets/figures/path_corridor.svg)

## 1. 直观理解

Lattice 是在预先设定的形状中进行选择，而这一次不再预设形状。我们在道路沿线按等间隔布置采样点，规定每个点左右可移动的范围，然后一次性求出连接最平滑的位置。这就像把一根弹性直尺放进两侧墙壁之间并松手，让它自然舒展。

由于该问题是一个 QP，可以快速找到唯一的最优解。不过，必须先决定从障碍物的左侧还是右侧绕行。核心问题是：**优化为我们解决了什么，又有哪些必须由人（或上游规划）来决定？**

![动态示例](results/animation.gif)

中间的障碍物横向移动。路径起初逐渐发生微调，到某一时刻会整体跳变到另一侧。

## 2. 问题定义

- **输入**：参考路径、各点的下界与上界 $l_i, u_i$、目标横向位置 $r_i$
- **输出**：各点的横向位置 $d_i$
- **假设**：偏离参考路径的航向角较小，且障碍物静止

| 符号 | 含义 |
| --- | --- |
| $h$ | 采样点间距（0.5 m） |
| $N$ | 采样点数量 |
| $w_0, w_2, w_3$ | 横向位置、二阶导数、三阶导数的权重 |
| $D_k$ | 生成 $k$ 阶导数的差分矩阵 |
| $\omega$ | 沿参考路径的空间频率（rad/m） |
| $\lambda$ | 波长 $2\pi/\omega$ |

## 3. 公式推导

**第 1 步：用导数表示平滑度。** 当偏离角较小时，路径曲率等于道路曲率加上 $d$ 的二阶导数：

$$
\kappa \approx \kappa_r + d'' \qquad (1)
$$

因此， $d''$ 越小，所需的转向角越小； $d'''$ 越小，转动方向盘越平缓。

**第 2 步：写出代价函数。** 点与点之间的导数用差分近似，其中 $d''$ 为 $(d_{i-1} - 2d_i + d_{i+1})/h^2$。

$$
J = h\left( w_0 \lVert d - r \rVert^2 + w_2 \lVert D_2 d \rVert^2 + w_3 \lVert D_3 d \rVert^2 \right) \qquad (2)
$$

**第 3 步：写出约束条件。**

$$
l_i \le d_i \le u_i, \qquad |(D_2 d)_i| \le d''_{max} \qquad (3)
$$

**第 4 步：整理为 QP 形式。** 将式 (2) 展开为 $\frac{1}{2}d^T P d + q^T d$，可得

$$
P = 2h(w_0 I + w_2 D_2^T D_2 + w_3 D_3^T D_3), \qquad q = -2h w_0 r \qquad (4)
$$

当 $w_0 > 0$ 时， $P$ 为正定矩阵，因此只要存在满足约束的可行点，最优解就是唯一的。此外，由于每个点仅与邻近点耦合， $P$ 是一个非零元素集中在对角线附近的带状矩阵。

## 4. 分析与预测

**平滑处理本质上是低通滤波器。** 在无约束且 $w_3 = 0$ 时，最优性条件为 $w_0(d - r) + w_2 d'''' = 0$。输入目标 $r = \sin(\omega s)$ 时，振幅按如下增益衰减：

$$
G(\omega) = \frac{1}{1 + (w_2/w_0)\omega^4} \qquad (5)
$$

振幅减半对应的波长为 $\lambda_{1/2} = 2\pi(w_2/w_0)^{1/4}$。权重比必须增大到 16 倍，该波长才会变为 2 倍。由于采样点间距有限，进行精确比较时需将 $\omega$ 替换为 $2\sin(\omega h/2)/h$。

**左右绕行选择是非凸的。** 从障碍物左侧通过的路径与从右侧通过的路径取平均，会直接穿过障碍物。因此，若有 $k$ 个障碍物，就需要分别求解 $2^k$ 个 QP。

> **预测**
> 1. 增益遵循式 (5)。当 $w_2/w_0 = 200$ 时，增益在波长 23.6 m 处降至一半。
> 2. 由于矩阵为带状矩阵，计算时间与采样点数量成正比。
> 3. 左右绕行选择不同，代价会有显著差异。

## 5. 实现

在 [path_qp.py](path_qp.py) 中，将差分矩阵构造为稀疏矩阵并传给 OSQP。

```python
hessian = 2.0 * h * (weights.offset * sparse.eye(n) + weights.second * second.T @ second
                     + weights.third * third.T @ third)                               # 式 (4)
constraints = sparse.vstack([sparse.eye(n), h**2 * second], format="csc")             # 式 (3)
```

第二个约束乘以 $h^2$ 是为了使各行的数值尺度保持相近。像 OSQP 这类一阶方法，在各行尺度差异过大时收敛会变慢。

通过在前方将走廊延长 2.7 m 来体现车长：因为当后轴位于障碍物前方 2.7 m 时，车头就已经处在障碍物旁边了。

## 6. 实验

**实验条件**：间距 0.5 m， $(w_0, w_2, w_3) = (1, 200, 2000)$， $d''_{max}$ = 0.1 1/m。完整表格见 [results/tables.md](results/tables.md)。

### 6.1 平滑的本质

![平滑效果](results/smoothing.png)

在无约束且 $w_3 = 0$ 的条件下输入正弦波。

| 波长 [m] | 预测增益 | 实测增益 |
| ---: | ---: | ---: |
| 10 | 0.0316 | 0.0316 |
| 20 | 0.3401 | 0.3401 |
| 25 | 0.5568 | 0.5568 |
| 40 | 0.8916 | 0.8916 |
| 80 | 0.9924 | 0.9924 |

预测 1 精确到小数点后四位。借助该公式，无需凭直觉挑选权重：只需先确定希望滤除的抖动波长，再反推出 $w_2/w_0$ 即可。

### 6.2 左右选择

![左右选择](results/sides.png)

在与 [Lattice](../04_frenet_lattice/README.zh.md) 相同的道路上求解了全部 8 种组合。

| 通过方向 | 代价 | 最大横向位置 [m] |
| --- | ---: | ---: |
| 右-左-右 | **161.5** | 2.14 |
| 左-左-右 | 242.6 | 3.26 |
| 右-左-左 | 259.0 | 3.37 |
| 右-右-右 | 290.6 | 3.60 |
| 左-左-左 | 340.1 | 3.37 |
| 左-右-右 | 374.4 | 3.60 |
| 右-右-左 | 390.8 | 3.60 |
| 左-右-左 | 474.6 | 3.60 |

预测 3 成立。最差选择的代价是最优选择的 2.9 倍。这 8 个解在各自对应的 QP 中全都是**最优解**。即使求解器给出“最优”的结果，那也只是在所给定走廊内的最优。

在这条道路上，对每个障碍物都选择避让幅度更小的一侧，在全局上也恰好是最优的，因为障碍物间距较远（约 40 m）。若障碍物相距较近，前面的选择会改变后续代价，这种做法便可能失效。

### 6.3 计算时间

| 采样点数 | 时间 [ms] |
| ---: | ---: |
| 200 | 6.9 |
| 400 | 7.8 |
| 800 | 9.3 |
| 1600 | 12.8 |
| 3200 | 19.8 |

计入固定开销后，预测 2 成立。结果接近直线 $6 + 0.0043N$ ms。在包含数百个点的常见规模下，准备求解器的固定时间高于实际求解时间。

**总结**：QP 能完美解决给定走廊内部的平滑问题，但无法决定走哪一条走廊。

## 7. 局限性

- **组合数呈指数增长**：10 个障碍物就有 1024 种组合。实际系统通常先用动态规划或 Lattice 选定走廊。
- **仅处理路径而不包含速度**：通常的做法是随后再以同样方式串联一个求解 $s(t)$ 的速度优化。
- **式 (1) 只是近似**：当横向偏移较大或道路曲率较大时，误差会增大。
- **不感知时间**：当障碍物移动时，还必须决定何时通过。[ST 图速度规划](../07_speed_planning/README.zh.md) 将相同的结构应用到了时间维度。

## 8. 自测题

1. 要将波长 10 m 的抖动衰减到 1/10 以下， $w_2/w_0$ 至少需要多大？

<details><summary>答案</summary>

需要满足 $1 + (w_2/w_0)\omega^4 \ge 10$。由于 $\omega = 2\pi/10 = 0.628$，因此 $w_2/w_0 \ge 9/0.156 \approx 58$。

</details>

2. 如果令 $w_0 = 0$ 会有什么问题？

<details><summary>答案</summary>

任意直线 $d = a + bs$ 的二阶和三阶导数均为 0，因此代价为 0。只要不触发约束，所有直线都同样优秀，解就不再唯一。

</details>

## 参考资料

**论文**

1. Y. Zhang, H. Sun, J. Zhou, J. Pan, J. Hu, J. Miao, [Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform](https://doi.org/10.1109/IV47402.2020.9304787), IEEE Intelligent Vehicles Symposium, 2020（[免费公开版](https://arxiv.org/abs/2112.02132)）<br>在走廊内通过 QP 求解路径规划的核心论文。
2. P. Bender, Ö. Ş. Taş, J. Ziegler, C. Stiller, [The Combinatorial Aspect of Motion Planning: Maneuver Variants in Structured Environments](https://doi.org/10.1109/IVS.2015.7225909), IEEE Intelligent Vehicles Symposium, 2015（[免费公开版](https://publikationen.bibliothek.kit.edu/1000135905)）<br>阐述为什么左右绕行选择是一个独立的组合问题。
3. H. Fan et al., [Baidu Apollo EM Motion Planner](https://arxiv.org/abs/1807.08048), arXiv, 2018<br>先决定从哪一侧通过、再用 QP 进行平滑优化的两阶段架构。

**延伸阅读**

- B. Stellato 等，*OSQP: An Operator Splitting Solver for Quadratic Programs*，Mathematical Programming Computation，2020
