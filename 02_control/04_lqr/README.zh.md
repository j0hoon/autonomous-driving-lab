<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# LQR

> **一句话总结**：分别为误差和转向分配代价，计算使总代价最小的反馈增益。
>
> **名称解析**：LQR = Linear Quadratic Regulator，线性二次调节器
>
> **缩写说明**：PID（Proportional-Integral-Derivative，比例-积分-微分） · DARE（Discrete Algebraic Riccati Equation，离散代数黎卡提方程） · MPC（Model Predictive Control，模型预测控制） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[PID](../01_pid/README.zh.md)、[Frenet 坐标系](../../00_foundations/01_frenet/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/04_lqr/run.py`
>
> **在线体验**：[在浏览器中调整参数的交互式演示](https://j0hoon.github.io/autonomous-driving-lab/lqr/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/04_lqr/README.md)

![LQR 误差状态](../../assets/figures/lqr_error_state.svg)

## 1. 直观理解

在 PID 中我们直接挑选增益，而 LQR 换了一个问题。它不问“增益应该设多大？”，而是让你决定 **“讨厌什么、讨厌到什么程度？”**

- 如果不希望车辆偏离路径，就增大误差权重 $q$。
- 如果不希望频繁大幅打方向盘，就增大转向权重 $r$。

之后，数学会为你算出最优增益。本节的核心问题只有一个：**“最优”这个词究竟能信到什么程度？**

![动态示例](results/animation.gif)

车辆从偏离路径 2 m 处出发。最上方转向代价很低的情况会发出超出转向执行器响应能力的过快指令，最终偏离路径。

## 2. 问题定义

- **输入**：误差状态 $\mathbf{x} = [e, \theta_e, \delta]^T$，路径曲率 $\kappa$
- **输出**：转向指令 $u$
- **假设**：误差足够小使线性模型成立、车速恒定、**转向无约束限制**

| 符号 | 含义 |
| --- | --- |
| $u$ | 转向指令（实际转向角 $\delta$ 会滞后跟随该指令） |
| $A, B$ | 离散时间状态矩阵、输入矩阵 |
| $Q, r$ | 状态权重矩阵、输入权重 |
| $K = [K_1, K_2, K_3]$ | 反馈增益 |
| $\kappa$ | 路径曲率 |
| $\tau$ | 转向执行器时间常数 |

## 3. 公式推导

**第 1 步：将误差运动写成线性模型。** 前两个方程是将 [Frenet 坐标系](../../00_foundations/01_frenet/README.zh.md)中的式 (5) 在小误差处线性化的结果。关键在于把转向滞后也纳入状态之中。

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = \frac{v}{L}\delta - v\kappa, \qquad \dot{\delta} = \frac{u - \delta}{\tau} \qquad (1)
$$

假设在控制周期内 $u$ 保持不变并做精确离散化，即可得到 $\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k$（以直道为基准）。

**第 2 步：定义代价函数。**

$$
J = \sum_{k=0}^{\infty} \left(\mathbf{x}_k^T Q \mathbf{x}_k + r u_k^2\right) \qquad (2)
$$

**第 3 步：将剩余代价表示为二次型。** 设从状态 $\mathbf{x}$ 出发的最小代价为 $\mathbf{x}^T P \mathbf{x}$，则当前一步的代价与下一步起的最小代价之和必须取最小值。对 $u$ 求导并令其为 0，即可得到最优输入。

$$
u = -K\mathbf{x}, \qquad K = (r + B^T P B)^{-1} B^T P A \qquad (3)
$$

将其代回原式，就得到关于 $P$ 的离散代数黎卡提方程（DARE）。

$$
P = Q + A^T P A - A^T P B (r + B^T P B)^{-1} B^T P A \qquad (4)
$$

**第 4 步：预先引入曲率前馈。** 在弯道上即使误差为 0 也需要一定的转向角。将该值作为前馈加上，并把状态中的 $\delta$ 改写为相对该前馈角的偏差。

$$
u = \delta_{ff} - K \begin{bmatrix} e \\
\theta_e \\
\delta - \delta_{ff} \end{bmatrix}, \qquad \delta_{ff} = \arctan(L\kappa) \qquad (5)
$$

## 4. 分析与预测

**如果没有前馈**，在半径为 $R$ 的圆弧上必须依靠误差产生 $\delta = u = \arctan(L/R)$。由于 $\theta_e = 0$，因此

$$
e_{ss} = -\frac{(1 + K_3)\arctan(L/R)}{K_1} \qquad (6)
$$

**转向存在速率限制。** 由于执行器试图以 $(u - \delta)/\tau$ 的速率运动，开始触及极限 $\dot{\delta}_{max}$ 的初始误差为

$$
e_{sat} = \frac{\tau \dot{\delta}_{max}}{K_1} \qquad (7)
$$

当误差大于该值时，式 (1) 的模型不再准确，LQR 的最优性与稳定性也就不再有保障。

> **预测**
> 1. 没有前馈时，车辆会按式 (6) 的大小产生稳态偏移；加入前馈后，稳态误差消失。
> 2. 减小 $r$ 以增大增益时，会在更小的初始误差下就开始出现饱和。
> 3. 因此，增益越大，在越小的初始误差下就越容易无法回到路径。

## 5. 代码实现

核心实现在 [lqr.py](lqr.py) 中。式 (4) 由 SciPy 求解。

```python
p = solve_discrete_are(a, b, np.diag([q_lateral, q_heading, 0.0]), np.array([[r]]))   # 式 (4)
self.gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]                          # 式 (3)
```

行驶过程中只需做一次矩阵乘法即可。

```python
x = np.array([lateral_error, heading_error, state.steer - feedforward])
return 0.0, float(feedforward - self.gain @ x)                                        # 式 (5)
```

车辆模型位于 [adlab/lateral_model.py](../../adlab/lateral_model.py)，并与 MPC 共用。

## 6. 实验

**实验条件**：轴距 2.7 m， $\tau$ = 0.2 s，转向速率限制 60 deg/s，控制周期 0.05 s，v = 10 m/s， $Q$ 的对角元素为 $(1, 1, 0)$。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 前馈的效果

![前馈](results/feedforward.png)

沿半径 50 m 的圆弧行驶的结果如下。

| r | $K_1$ | 预测：仅反馈 [m] | 实测：仅反馈 [m] | 实测：含前馈 [m] |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0.819 | -0.161 | -0.161 | 0.000 |
| 10 | 0.281 | -0.360 | -0.357 | 0.001 |
| 100 | 0.094 | -0.875 | -0.861 | 0.003 |

预测 1 的误差在 2% 以内。无论代价函数设计得多么精细，**如果不告知路径曲率，就一定会留下稳态误差。**

### 6.2 为什么大增益会带来危险

![饱和](results/saturation.png)

在直道上以 0.1 m 为步长逐步增大初始误差，找出首次无法回到路径的临界点。

| r | $K_1$ | 预测：饱和起始 [m] | 实测：无法回归起始 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 2.259 | 0.09 | 0.7 |
| 1 | 0.819 | 0.26 | 2.1 |
| 10 | 0.281 | 0.74 | 10 以内未出现 |
| 100 | 0.094 | 2.24 | 10 以内未出现 |

预测 2 与预测 3 的变化趋势完全符合。不过式 (7) 只是饱和**开始**的位置；在本实验中，实际失效发生在大约为其 8 倍的误差处。短暂的饱和尚可承受，但一旦饱和持续过久，方向盘就来不及回正，从而使振荡不断放大。

**总结**：LQR 的“最优”只是在没有转向限制的理想世界中的最优。 $r$ 不仅决定乘坐舒适性，还决定了系统的安全裕度。

## 7. 局限性

- **不感知约束**：第 6.2 节的失效正是这一问题的体现。[MPC](../05_mpc/README.zh.md) 通过将约束直接写入优化问题来解决它。
- **不看前方道路**：前馈仅使用当前位置处的曲率，因此会滞后与转向延迟相当的时间。
- **增益随速度变化**：由于 $A$ 和 $B$ 会随 $v$ 改变，工程实践中通常会按速度制作增益查找表（gain scheduling）来使用。

## 8. 思考题

1. 如果把状态权重 $Q$ 和输入权重 $r$ 同时放大 10 倍，增益会如何变化？

<details><summary>答案</summary>

不会变化。式 (2) 的总代价只是整体放大了 10 倍，使代价最小化的输入完全相同。真正起作用的是两个权重之间的比值。

</details>

2. 如果从状态中去掉 $\delta$，只使用 $[e, \theta_e]$，会出现什么问题？

<details><summary>答案</summary>

模型会认为转向指令能够瞬间执行到位。若把基于该模型求得的较大增益直接用于存在转向延迟的实际车辆，可能会引发振荡甚至失稳。

</details>

## 参考资料

**论文**

1. R. E. Kalman, [Contributions to the Theory of Optimal Control](https://doi.org/10.1109/9780470544334.ch8), Boletín de la Sociedad Matemática Mexicana, 1960<br>LQR 与黎卡提方程的奠基性论文（链接为 IEEE 再版版本）。
2. H. Peng, M. Tomizuka, [Preview Control for Vehicle Lateral Guidance in Highway Automation](https://doi.org/10.1115/1.2899196), Journal of Dynamic Systems, Measurement, and Control, 1993<br>利用前方道路曲率作为前馈的横向控制。
3. N. R. Kapania, J. C. Gerdes, [Design of a Feedback-Feedforward Steering Controller for Accurate Path Tracking and Stability at the Limits of Handling](https://doi.org/10.1080/00423114.2015.1055279), Vehicle System Dynamics, 2015<br>反馈与前馈的分工，以及稳态误差与稳定性之间的权衡。

**延伸阅读**

- B. D. O. Anderson, J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice Hall, 1990
- J. M. Snider, *Automatic Steering Methods for Autonomous Automobile Path Tracking*, CMU-RI-TR-09-08, 2009
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的 LQR 转向控制示例
