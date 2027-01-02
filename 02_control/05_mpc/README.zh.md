<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# MPC

> **一句话总结**：预测未来运动，规划出满足极限约束的最优转向序列，仅执行第一步指令后重新规划。
>
> **名称解析**：MPC = Model Predictive Control，模型预测控制
>
> **缩写**：LQR（Linear Quadratic Regulator，线性二次调节器）· QP（Quadratic Programming，二次规划）· OSQP（Operator Splitting Quadratic Program，求解 QP 的开源库）· RMS（Root Mean Square，均方根） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[LQR](../04_lqr/README.zh.md)、[最小二乘与 QP](../../00_foundations/02_least_squares_qp/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/05_mpc/run.py`
>
> **在线体验**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/mpc/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/05_mpc/README.md)

![MPC 预测时域](../../assets/figures/mpc_horizon.svg)

## 1. 直观理解

下国际象棋时，我们会提前预判几步，走一步后观察对手的应对再重新思考。Model Predictive Control（MPC）也是如此。

1. 规划未来 1.5 秒内的转向控制序列。
2. 只执行前 0.05 秒的指令。
3. 根据新测得的状态重新规划。

LQR 同样会最小化代价函数。本节的核心问题只有一个：**付出每步重新计算的开销，我们换来了什么？**

![动态示例](results/animation.gif)

从偏离路径 3 m 处出发，只有知道转向速率限制的 MPC 能重新回到路径上。

## 2. 问题定义

- **输入**：误差状态 $\mathbf{x} = [e, \theta_e, \delta]^T$、**前方路径曲率** $\kappa_0, \dots, \kappa_{N-1}$
- **输出**：转向指令 $u_0$
- **假设**：误差足够小使线性模型成立，且车速恒定

| 符号 | 含义 |
| --- | --- |
| $N$ | 预测时域的步数（每一步对应控制周期 0.05 s） |
| $u_k$ | 第 $k$ 步的转向指令 |
| $\mathbf{U}, \mathbf{X}$ | 整个时域内的控制指令与预测状态堆叠向量 |
| $A, B, D$ | 对应状态、输入与曲率的离散时间矩阵 |
| $q, r$ | 横向误差与控制输入的权重 |
| $\delta_{ff}$ | 曲率所需的前馈转向角 $\arctan(L\kappa)$ |
| $\tau, \dot{\delta}_{max}$ | 转向时间常数、转向速率限制 |

## 3. 公式推导

**第 1 步：预测未来。** 在与 LQR 相同的模型中加入曲率项。

$$
\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k + D\kappa_k \qquad (1)
$$

将该式迭代 $N$ 次并堆叠起来，整个未来轨迹就表示为当前状态与控制指令的一次线性式。

$$
\mathbf{X} = F\mathbf{x}_0 + G\mathbf{U} + H\boldsymbol{\kappa} \qquad (2)
$$

**第 2 步：定义代价。** 在有限时域内计算与 LQR 相同的代价。转向角越接近道路所需的 $\delta_{ff}$（而非 0）越好。

$$
J = \sum_{k=1}^{N} \left(q e_k^2 + \theta_{e,k}^2\right) + r\sum_{k=0}^{N-1} \left(u_k - \delta_{ff,k}\right)^2 \qquad (3)
$$

**第 3 步：将极限加入约束。** 转向角不能超过 $\delta_{max}$。此外，由于执行器速率为 $(u - \delta)/\tau$，转向速率限制决定了指令最多能超前当前转向角多少。

$$
|u_k| \le \delta_{max}, \qquad |u_k - \delta_k| \le \tau\dot{\delta}_{max} \qquad (4)
$$

**第 4 步：求解 QP。** 将式 (2) 代入 (3) 后，代价是 $\mathbf{U}$ 的二次函数，约束是一次线性式。这类问题称为 [quadratic program（QP，二次规划）](../../00_foundations/02_least_squares_qp/README.zh.md)，总能快速求得全局最优解。

$$
\min_{\mathbf{U}} \frac{1}{2}\mathbf{U}^T P \mathbf{U} + \mathbf{g}^T\mathbf{U} \quad \text{s.t.} \quad \mathbf{l} \le C\mathbf{U} \le \mathbf{h} \qquad (5)
$$

## 4. 分析与预测

若式 (4) 的约束未触发，MPC 就是有限时域的 LQR。增大时域后，式 (3) 逼近 LQR 的无穷时域代价，因此**第一步指令的增益会收敛到 LQR 增益。**

由此可见，两者的差异只来自两个方面：

- **曲率前瞻**：LQR 只知道当前曲率，而 MPC 知道前方的曲率变化。
- **约束处理**：预先知道会触及极限时，就能在规划中留出回正方向盘的时间。

> **预测**
> 1. 增大 $N$ 时，MPC 的增益会收敛到 LQR 增益。
> 2. 即使增益相同，MPC 在弯道上的误差也更小。
> 3. 即使在 LQR 失效的大初始误差下，加入转向速率约束的 MPC 也能回到路径。

## 5. 代码实现

核心实现位于 [mpc.py](mpc.py)。QP 通过开源求解器 [OSQP](https://osqp.org) 求解。固定不变的矩阵在初始化时构建一次，行驶过程中只需更新向量。

```python
drift = self.free @ x + self.from_curvature @ curvature                            # 式 (2) 中 U = 0 的部分
steer_ref = np.arctan(self.params.wheelbase * curvature)
lower, upper = self.bounds(state.steer)                                            # 式 (4)
self.solver.update(q=self.weighted_input @ drift - self.r * steer_ref, l=lower, u=upper)
result = self.solver.solve()                                                       # 式 (5)
```

最后只返回 `result.x[0]`，即第一步控制指令。

## 6. 实验

**条件**：轴距 2.7 m， $\tau$ = 0.2 s，转向角限制 35 deg，转向速率限制 60 deg/s，控制周期 0.05 s，v = 10 m/s。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 需要向前看多远

![预测时域](results/horizon.png)

在 $q = r = 1$ 下仅改变 $N$。最大特征值模越接近 1，误差衰减得越慢。

| N | 预测时间 [s] | 与 LQR 增益差异 [%] | 最大特征值模 | S 形弯道横向误差 RMS [m] | 平均计算耗时 [ms] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 0.15 | 92.21 | 0.992 | 0.0529 | 0.14 |
| 5 | 0.25 | 70.55 | 0.971 | 0.0112 | 0.15 |
| 10 | 0.5 | 8.24 | 0.865 | 0.0021 | 0.15 |
| 30 | 1.5 | 0.02 | 0.845 | 0.0018 | 0.19 |
| 50 | 2.5 | 0.00 | 0.845 | 0.0018 | 0.28 |
| LQR | - | 0 | 0.845 | 0.0045 | 0.04 |

预测 1 成立。向前看 1.5 秒时，增益差异降至 0.02%。预测 2 也成立。即使在增益几乎相同的 $N$ = 30 下，S 形道路的误差也只有 LQR 的 40%。这一差异全部来自曲率前瞻。

相反，如果只看 0.15 秒，转向还来不及使车辆产生明显运动，规划就已结束，控制器几乎什么都没做。

### 6.2 考虑约束后会有什么不同

![约束的作用](results/constraints.png)

将三种控制器的权重统一设为 $q$ = 10、 $r$ = 1，并在直线道路上逐步增大初始误差。表中数值为横向误差 RMS [m]。

| 初始误差 [m] | LQR | 仅含转向角约束的 MPC | 含转向角与转向速率约束的 MPC |
| ---: | ---: | ---: | ---: |
| 0.5 | 0.071 | 0.071 | 0.068 |
| 1 | 失败 | 失败 | 0.150 |
| 2 | 失败 | 失败 | 0.336 |
| 3 | 失败 | 失败 | 0.536 |

预测 3 成立。右侧图像清晰展示了差异：感知约束的 MPC（蓝色）在转向角达到 16 deg 时便开始回正方向盘，而另外两者继续打大方向盘，错过了回正时机。

中间这一列尤为关键。**仅仅使用了 MPC 并不能保证安全。** 必须将实际会触发的极限写进模型中才能奏效。本仓库最初实现的 MPC 也正是因为缺少转向速率约束而以完全相同的方式失败了。

**小结**：计算耗时约为 LQR 的 5 倍，但仅 0.2 ms，相对 50 ms 的控制周期而言微不足道。以此为代价，换来了曲率前瞻与约束处理能力。

## 7. 局限性

- **能力受限于模型精度**：模型中未体现的极限或延迟无法规避，6.2 节的中间列就是例证。
- **基于线性模型**：当误差很大或车速变化时，需要采用非线性 MPC 或每步重新线性化的方法。
- **可能无解**：若像避障那样加入状态约束，QP 可能出现无解的情况。本文仅包含输入约束，因此维持当前转向角的可行解始终存在。
- **不感知碰撞**：即使前方有墙也会继续沿着路径跟踪。在来不及之前主动刹停的任务由 [安全滤波器](../07_safety_filter/README.zh.md) 负责。

## 8. 思考题

1. 当转向速率限制为 60 deg/s、 $\tau$ = 0.2 s 时，转向指令最多能超前当前转向角多少度？

<details><summary>答案</summary>

由式 (4) 可得 $\tau\dot{\delta}_{max} = 0.2 \times 60 = 12$ deg。

</details>

2. 既然已经算出了整个时域的规划序列，为什么只执行第一步指令而丢弃其余部分？

<details><summary>答案</summary>

模型与真实系统总存在细微偏差，且存在外部扰动。每一步都从新测得的状态重新规划，才能防止误差累积。正是这种滚动重复使规划变成了反馈控制。

</details>

## 参考资料

**论文**

1. J. Richalet, A. Rault, J. L. Testud, J. Papon, [Model Predictive Heuristic Control](https://doi.org/10.1016/0005-1098%2878%2990001-8), Automatica, 1978<br>提出预测模型与滚动时域思想的早期经典文献。
2. P. Falcone, F. Borrelli, J. Asgari, H. E. Tseng, D. Hrovat, [Predictive Active Steering Control for Autonomous Vehicle Systems](https://doi.org/10.1109/TCST.2007.894653), IEEE Transactions on Control Systems Technology, 2007<br>将转向角与转向速率约束引入车辆 MPC 的代表性论文。
3. J. B. Rawlings, D. Q. Mayne, M. M. Diehl, [Model Predictive Control: Theory, Computation, and Design, 2nd ed.](https://sites.engineering.ucsb.edu/~jbraw/mpc/), Nob Hill Publishing, 2017<br>涵盖预测时域、稳定性与 QP 构造的标准教材（免费公开）。

**扩展阅读**

- B. Stellato et al., *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
- [MPCC](https://github.com/alexliniger/MPCC)：面向竞速场景的非线性 MPC 扩展示例
