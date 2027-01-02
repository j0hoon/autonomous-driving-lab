<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 最小二乘与 QP

> **一句话总结**：寻找二次代价最小的点。无约束时为最小二乘，带线性约束时为 QP。
>
> **全称**：QP = Quadratic Programming，二次规划
>
> **缩写**：MPC（Model Predictive Control，模型预测控制）· KKT（Karush-Kuhn-Tucker，提出带约束最优解条件的三位学者姓氏）· QR（将矩阵分解为正交矩阵 Q 与上三角矩阵 R 乘积的分解）· OSQP（Operator Splitting Quadratic Program，开源 QP 求解库）
>
> **前置阅读**：无 · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 00_foundations/02_least_squares_qp/run.py`
>
> **动手试试**：[在浏览器中调参的交互式查看器](https://j0hoon.github.io/autonomous-driving-lab/least_squares_qp/?lang=zh)

![QP 的几何意义](../../assets/figures/qp_geometry.svg)

## 1. 直观理解

自动驾驶中的许多问题具有相同的数学结构。

- **路径拟合**：使曲线与测量点之间的偏差最小。
- **MPC**：在满足转向限幅的前提下，使未来跟踪误差最小。
- **状态估计**：寻找与所有传感器测量值最吻合的位姿。

当代价函数为二次型时，地形呈碗状，且碗底唯一。图中的蓝色椭圆是该碗形曲面的等高线。存在约束时，必须在橙色矩形框内找到最低点。这里有一个常见误区：**先找到碗底，再把它截断回框内不行吗？**

![动态示例](results/animation.gif)

投影梯度下降会沿着矩形边界滑动并收敛到最优解。红色方块则是直接截断无约束最优解得到的点。

## 2. 问题定义

- **输入**：矩阵 $A$ 与向量 $\mathbf{b}$（最小二乘），或 $P, \mathbf{g}$ 及上下界（QP）
- **输出**：使代价最小的 $\mathbf{u}$
- **假设**： $A$ 的列向量线性无关，且 $P$ 为对称正定矩阵

| 符号 | 含义 |
| --- | --- |
| $\mathbf{u}$ | 待求变量（多项式系数、转向输入等） |
| $P, \mathbf{g}$ | 代价函数的二次项矩阵与一次项向量 |
| $\mathbf u_{\min}$, $\mathbf u_{\max}$ | 各分量的下界与上界 |
| $c$ | 条件数，最大方向尺度与最小方向尺度之比 |
| $\epsilon$ | 双精度浮点数的相对舍入误差，约 $2.2 \times 10^{-16}$ |

## 3. 公式推导

**第 1 步：建立最小二乘问题。** 当方程数量多于未知数时，无法同时精确满足所有方程，因此改为极小化残差平方和。

$$
\min_{\mathbf{u}} \lVert A\mathbf{u} - \mathbf{b} \rVert^2 \qquad (1)
$$

**第 2 步：求导并令其为零。** 在碗底处梯度为零。

$$
A^T A\mathbf{u} = A^T\mathbf{b} \qquad (2)
$$

这就是正规方程。数值上更稳妥的做法是进行 $A = QR$ 分解。由于 $Q$ 不改变向量长度，原问题化简为一个小规模三角方程组。

$$
R\mathbf{u} = Q^T\mathbf{b} \qquad (3)
$$

**第 3 步：加入约束即成为 QP。** 将式 (1) 展开得到二次型，对应 $P = 2A^T A$， $\mathbf{g} = -2A^T\mathbf{b}$。

$$
\min_{\mathbf{u}} \frac{1}{2}\mathbf{u}^T P\mathbf{u} + \mathbf{g}^T\mathbf{u}
\quad \text{subject to} \quad \mathbf{u}_{\min} \leq \mathbf{u} \leq \mathbf{u}_{\max} \qquad (4)
$$

**第 4 步：推导最优性条件。** 记梯度为 $\mathbf{q} = P\mathbf{u} + \mathbf{g}$，则每个分量必须满足以下三种情况之一：

- 位于框内部： $q_i = 0$。已无下降空间。
- 触及上界： $q_i \leq 0$。若继续下降就必须越出框外。
- 触及下界： $q_i \geq 0$。同理。

这就是盒式约束下的 KKT 条件。从几何上看，如图中所示，最优解就是**等高线与矩形边界相切的点**。

**第 5 步：迭代求解。** 沿负梯度方向迈出一步，若超出边界则投影回框内最近的点。

$$
\mathbf{u} \leftarrow \text{clip}\left(\mathbf{u} - \alpha(P\mathbf{u} + \mathbf{g})\right), \qquad \alpha = \frac{2}{\lambda_{min} + \lambda_{max}} \qquad (5)
$$

其中 $\lambda$ 为 $P$ 的特征值。与最后一次性截断不同，由于每一步都截断并继续沿可行域下降，最终能够收敛到式 (4) 的最优解。

## 4. 分析与预测

**正规方程会将条件数平方。** $A^T A$ 的条件数为 $c^2$，因此数值计算误差的量级如下：

$$
\text{正规方程: } \epsilon c^2, \qquad \text{QR: } \epsilon c \quad \text{(残差较小时)} \qquad (6)
$$

**直接截断忽略了变量之间的耦合。** 设有两个变量，无约束碗底位于 $(m_1, m_2)$；若仅有 $u_1$ 触及上界 $\bar{u}_1$，则剩余变量 $u_2$ 的最优值为：

$$
u_2 = m_2 + \frac{P_{21}}{P_{22}}(m_1 - \bar{u}_1) \qquad (7)
$$

当 $P_{21} \neq 0$ 时， $u_1$ 受限后 $u_2$ 也必须随之调整。直接截断会漏掉这一修正项。

**梯度下降在狭长碗形曲面中收敛较慢。** 单步误差缩减比例的上界为：

$$
\rho = \frac{c - 1}{c + 1} \qquad (8)
$$

> **预测**
> 1. 正规方程的误差与 $c^2$ 成正比，QR 的误差与 $c$ 成正比。
> 2. 碗越狭长且倾斜，截断解的代价越高；若为圆形则两者无差异。
> 3. 梯度下降的收敛速率遵循式 (8)。

## 5. 代码实现

核心代码位于 [qp.py](qp.py)。

```python
np.linalg.solve(a.T @ a, a.T @ b)                    # 式 (2)

q, r = np.linalg.qr(a)
np.linalg.solve(r, q.T @ b)                          # 式 (3)

u = np.clip(u - step * (p @ u + g), lower, upper)    # 式 (5), 迭代
```

手写实现的式 (5) 已通过与开源求解器 [OSQP](https://osqp.org) 对比验证了正确性。

## 6. 实验

完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 同一公式，不同精度

![条件数与误差](results/conditioning.png)

**条件**：将 100 m 道路的 $x$ 归一化到 0~1 后做多项式拟合，真实系数全为 1，无噪声

| 阶数 | $c$ | 正规方程 预测 / 实测 | QR 预测 / 实测 |
| ---: | ---: | ---: | ---: |
| 2 | 2.3e+01 | 1e-13 / 1e-13 | 5e-15 / 3e-15 |
| 4 | 6.8e+02 | 1e-10 / 3e-11 | 2e-13 / 1e-13 |
| 6 | 2.1e+04 | 1e-07 / 4e-08 | 5e-12 / 3e-12 |
| 8 | 6.8e+05 | 1e-04 / 2e-05 | 2e-10 / 3e-11 |

结果与预测 1 的变化斜率一致。式 (6) 给出的是量级估计而非精确值，因此实测误差通常略小于预测值。在 8 阶时，两种方法的精度相差约 100 万倍。

其实还有更简单的解决办法。只要把 $x$ 的范围从 0~1 平移缩放到 -1~1，8 阶问题的条件数就会从 6.8e+05 降到 5.4e+02，正规方程的误差也从 2e-05 降到 2e-11。**合理定义变量尺度比挑选算法更优先。**

### 6.2 为什么不能直接截断

**条件**：碗底 (2.0, 1.2)，边界框 $[-1, 1]^2$，将碗轴旋转 35 deg 并改变条件数

| $c$ | 截断解 | QP 解 | 代价倍率 |
| ---: | ---: | ---: | ---: |
| 1 | (1.00, 1.00) | (1.00, 1.00) | 1.00 |
| 3 | (1.00, 1.00) | (1.00, 0.80) | 1.07 |
| 10 | (1.00, 1.00) | (1.00, 0.60) | 1.80 |
| 30 | (1.00, 1.00) | (1.00, 0.53) | 4.03 |

结果符合预测 2，且 QP 求得的 $u_2$ 与式 (7) 完全一致。代价按相对碗底的增量进行比较。只有在碗呈圆形时截断解才正确；当 $c = 30$ 时，截断解的代价达到 QP 解的 4 倍。所有算例中，手写实现与 OSQP 求解结果之差均不超过 3e-12。

这正是控制章节中的 [MPC](../../02_control/05_mpc/README.zh.md) 将转向限幅作为显式约束、而不在最后直接截断的原因。

### 6.3 条件数与迭代次数

![梯度下降收敛曲线](results/convergence.png)

| $c$ | 预测 $\rho$ | 实测 $\rho$ |
| ---: | ---: | ---: |
| 3 | 0.500 | 0.500 |
| 10 | 0.818 | 0.818 |
| 100 | 0.980 | 0.980 |

结果符合预测 3。当 $c = 100$ 时，将误差缩小到十分之一大约需要 115 次迭代。这也是需要在每个控制周期内求解的 MPC 采用专用求解器的原因。

**总结**：直接截断仅在变量彼此解耦时才成立，而条件数同时决定了求解精度与收敛速度。

## 7. 局限性

- **对异常值敏感**：由于对误差取平方，单个严重偏离的测量点就会拉偏整体结果。需要改用 Huber 损失等鲁棒代价，或预先剔除异常值。
- **仅在凸问题时存在唯一极小值**：诸如避障中“从左侧还是右侧绕行”的离散选择问题无法写成单个 QP。
- **无法直接求解非线性模型**：必须在当前解附近反复线性化并迭代求解一系列 QP。

## 8. 思考题

1. 若 $P$ 为对角矩阵，截断解是否一定等于 QP 解？

<details><summary>答案</summary>

是的。当 $P$ 为对角矩阵时，代价按分量完全可分，各个变量可以独立求解。在式 (7) 中同样有 $P_{21} = 0$，耦合修正项消失。即使碗形狭长，只要主轴与边界框平行，直接截断就是精确解。

</details>

2. 若用正规方程求解条件数为 $10^8$ 的问题，会发生什么？

<details><summary>答案</summary>

由式 (6) 可知，误差量级为 $2.2 \times 10^{-16} \times 10^{16} \approx 2$，可能会丢失全部有效数字。若改用 QR 分解，误差量级约为 $2 \times 10^{-8}$。

</details>

## 参考资料

**论文**

1. P. Businger, G. H. Golub, [Linear Least Squares Solutions by Householder Transformations](https://doi.org/10.1007/BF01436084), Numerische Mathematik, 1965<br>提出不构造正规方程而直接通过 QR 分解求解最小二乘问题的早期经典文献。
2. B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd, [OSQP: An Operator Splitting Solver for Quadratic Programs](https://doi.org/10.1007/s12532-020-00179-2), Mathematical Programming Computation, 2020 ([免费公开版](https://arxiv.org/abs/1711.08013))<br>本仓库所使用 QP 求解器的迭代公式与收敛判据来源。
3. S. Boyd, L. Vandenberghe, [Convex Optimization](https://doi.org/10.1017/CBO9780511804441), Cambridge University Press, 2004 ([免费公开版](https://web.stanford.edu/~boyd/cvxbook/))<br>系统阐述带约束优化的最优性条件与收敛速率的标准教材。

**延伸阅读**

- L. N. Trefethen, D. Bau, *Numerical Linear Algebra*, SIAM, 1997
