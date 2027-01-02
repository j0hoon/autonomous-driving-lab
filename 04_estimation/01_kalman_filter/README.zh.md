<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kalman Filter

> **一句话总结**：按各自不确定性的反比融合预测与测量，同时计算融合结果的确定程度。
>
> **名称由来**：Kalman Filter = 卡尔曼滤波器。以其提出者 Rudolf E. Kálmán 的名字命名
>
> **缩略词**：GPS（Global Positioning System，全球定位系统）· NEES（Normalized Estimation Error Squared，归一化估计误差平方）· RMSE（Root Mean Square Error，均方根误差）· EKF（Extended Kalman Filter，扩展卡尔曼滤波器）· UKF（Unscented Kalman Filter，无迹卡尔曼滤波器）· NIS（Normalized Innovation Squared，归一化新息平方） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[最小二乘与 QP](../../00_foundations/02_least_squares_qp/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 04_estimation/01_kalman_filter/run.py`
>
> **在线体验**：[可在浏览器中调参的交互式演示](https://j0hoon.github.io/autonomous-driving-lab/kalman_filter/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/04_estimation/01_kalman_filter/README.md)

![预测与测量的结合](../../assets/figures/kalman_update.svg)

## 1. 直觉

GPS 测量会跳变约 1.5 m。相反，“1 秒前从这里以 10 m/s 行驶”的预测虽然平滑，但会随时间推移逐渐漂移。两者都有一定的可信度，但两者都不完全准确。

Kalman filter 对两者做加权平均，给更确定的一方分配更大的权重。融合后的结果比单独使用任何一方都更确定。

但有一个前提：各自有多确定，**必须由人来告诉滤波器**。核心问题是：**如果把不确定性设错了会发生什么，又该如何察觉？**

![动态示例](results/animation.gif)

三个滤波器观察同一段行驶过程。竖线表示真实位置。最上方的滤波器分布很窄、显得非常自信，却经常出现较大偏差。

## 2. 问题定义

- **输入**：上一时刻的估计与协方差、新测量值 $z$、噪声大小 $Q, R$
- **输出**：新估计 $\hat{x}$ 与协方差 $P$
- **假设**：模型为线性，噪声服从均值为 0 的正态分布且相互独立

| 符号 | 含义 |
| --- | --- |
| $x$ | 状态：位置与速度 |
| $F, Q$ | 运动模型及其过程噪声协方差 |
| $H, R$ | 测量模型及其测量噪声协方差 |
| $P$ | 估计误差协方差（滤波器认为的值） |
| $K$ | Kalman 增益 |
| $T$ | 时间步长（0.1 s） |
| $\sigma_a, \sigma_z$ | 加速度噪声（1 m/s²），GPS 噪声（1.5 m） |

## 3. 公式推导

**第 1 步：预测。** 沿模型向前推进一步，原有误差会经 $F$ 传播并叠加新的过程噪声。

$$
x^- = F\hat{x}, \qquad P^- = FPF^T + Q \qquad (1)
$$

**第 2 步：与测量融合。** 用增益 $K$ 按测量值与预测测量值之差进行修正。

$$
\hat{x} = x^- + K(z - Hx^-) \qquad (2)
$$

新误差是缩小为 $(I - KH)$ 倍的预测误差与放大为 $K$ 倍的测量噪声之和。由于两者相互独立，

$$
P = (I - KH)P^-(I - KH)^T + KRK^T \qquad (3)
$$

**第 3 步：选择增益。** 将 $P$ 的迹（即均方误差的期望）对 $K$ 求导并令其为 0，可得

$$
K = P^-H^T(HP^-H^T + R)^{-1} \qquad (4)
$$

即使 $K$ 不是最优的，式 (3) 依然成立。第 4 节将利用这一性质。

**第 4 步：应用于车辆。** 假设加速度在一个步长内保持恒定，并在步与步之间随机变化，则

$$
F = \begin{bmatrix} 1 & T \\
0 & 1 \end{bmatrix}, \qquad Q = \sigma_a^2 \begin{bmatrix} T^4/4 & T^3/2 \\
T^3/2 & T^2 \end{bmatrix} \qquad (5)
$$

## 4. 分析与预测

**增益无需查看数据即可确定。** 式 (1)、(3)、(4) 中并不包含测量值 $z$。因此， $K$ 会收敛到一个仅由噪声比值决定的常数。在该模型下存在闭式解：

$$
\Lambda = \frac{\sigma_a T^2}{\sigma_z}, \qquad \rho = \frac{4 + \Lambda - \sqrt{8\Lambda + \Lambda^2}}{4}, \qquad \alpha = 1 - \rho^2, \qquad \beta = 2(2 - \alpha) - 4\sqrt{1 - \alpha} \qquad (6)
$$

位置增益为 $\alpha$，速度增益为 $\beta/T$，位置误差的标准差为 $\sigma_z\sqrt{\alpha}$。

**一致性通过 NEES 衡量。** 它是误差 $e$ 按滤波器所相信的协方差归一化后的值：

$$
\epsilon = e^T P^{-1} e, \qquad E[\epsilon] = \text{tr}(P^{-1}P_{real}) \qquad (7)
$$

如果滤波器相信的 $P$ 与真实误差协方差 $P_{real}$ 一致，其期望等于状态维数 $n$。若大于 $n$ 则说明**过度自信**，若小于 $n$ 则说明**信心不足**。当 $Q$ 设定有误时，将此时的 $K$ 与真实的 $Q$ 代入式 (1)、(3) 迭代即可求得 $P_{real}$。

> **预测**
> 1. 位置增益收敛到 0.109，位置误差收敛到 0.495 m，仅为单独使用 GPS 时的 1/3。
> 2. 低估噪声比高估噪声危险得多。
> 3. 若将噪声假设为真实值的 0.3 倍，RMSE 会增至 1.4 倍，而 NEES 会增至 6 倍。

## 5. 实现

以下几乎涵盖了 [kalman.py](kalman.py) 的全部代码。

```python
def predict(x, P, F, Q):
    return F @ x, F @ P @ F.T + Q                                   # 式 (1)

def update(x, P, z, H, R):
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T                                 # 式 (4)
    residual = np.eye(len(P)) - K @ H
    return x + K @ (z - H @ x), residual @ P @ residual.T + K @ R @ K.T    # 式 (2), (3)
```

许多代码会把协方差更新写成更简短的 $(I - KH)P^-$。式 (3) 的长形式即使在舍入误差不断累积时，也能很好地保持对称性与正定性。

## 6. 实验

**条件**：200 次各 60 秒的行驶仿真，前 20 秒不计入统计。完整表格见 [results/tables.md](results/tables.md)。

### 6.1 增益真的固定吗

![增益](results/gain.png)

| 指标 | 预测值 | 实测值 |
| --- | ---: | ---: |
| 位置增益 | 0.1090 | 0.1090 |
| 速度增益 [1/s] | 0.0629 | 0.0629 |
| 位置误差标准差 [m] | 0.495 | 0.496 |
| 落在 $2\sigma$ 内的比例 | 0.954 | 0.953 |

预测 1 成立。滤波器报告的不确定性也与实际情况一致。

### 6.2 如果把噪声设错了

![一致性](results/consistency.png)

实验中提供了准确的 GPS 噪声，仅将加速度噪声设错。

| 假设值 / 真实值 | 预测 RMSE [m] | 实测 RMSE [m] | 预测 NEES | 实测 NEES |
| ---: | ---: | ---: | ---: | ---: |
| 0.03 | 3.505 | 3.722 | 1109 | 1204 |
| 0.1 | 1.429 | 1.495 | 100.6 | 106.6 |
| 0.3 | 0.690 | 0.705 | 12.03 | 12.28 |
| **1** | **0.495** | **0.496** | **2.00** | **1.99** |
| 3 | 0.571 | 0.569 | 1.13 | 1.12 |
| 10 | 0.740 | 0.738 | 1.06 | 1.05 |
| 30 | 0.930 | 0.930 | 1.08 | 1.08 |

预测 2 和 3 成立。将噪声高估为 3 倍时，RMSE 仅恶化 15%；而低估为 0.1 倍时，效果就退化到几乎等于不用滤波器、直接使用 GPS。在 0.03 倍时，实测值比预测值高出 6%，原因似乎是增益过小，导致初始速度误差在 20 秒后仍未消除。

关键在于两条曲线的形状截然不同。RMSE 变化平缓，而 NEES 急剧飙升。在 0.3 倍时，0.7 m 的误差看起来似乎还算合理；但 NEES 告诉我们，该滤波器**以为自己的误差比实际小 2.5 倍**。接收到这种估计结果的规划器会留出过小的安全余量。

**总结**：滤波器的输出不是单一的估计值，而是“估计值与不确定性”的成对结果。RMSE 只检验前者，NEES 则同时检验两者。

## 7. 局限性

- **必须满足线性假设**：一旦模型中引入航向角，线性假设就会被打破。[EKF 与 UKF](../02_ekf_ukf/README.zh.md) 将解决这一问题。
- **对异常值敏感**：在正态分布假设下几乎不可能出现跳变 10 m 的 GPS 数据，因此一旦出现，滤波器会直接相信并被其拉偏。
- **NEES 需要真值**：实车上无法获得真值，因此需要改用 NIS，以相同的方法检验测量值与预测值之间的残差。
- **只懂一种运动模型**：直行的车辆一旦转弯，滤波器就会明显滞后。同时使用多个模型的方法将在[其他车辆跟踪](../../06_prediction/01_imm/README.zh.md)中介绍。

## 8. 思考题

1. 如果同时把 GPS 噪声和加速度噪声都错误地高估为真实值的 2 倍，估计值会怎样变化？

<details><summary>答案</summary>

式 (6) 中的 $\Lambda$ 是比值，因此保持不变。增益和估计值都不会改变。但 $P$ 会变成原来的 4 倍，导致 NEES 变为原来的 1/4。

</details>

2. 如果 NEES 的平均值恰好为 2，是否就能说明滤波器很准确？

<details><summary>答案</summary>

不能。这只说明滤波器是“诚实”的。即使误差很大，只要滤波器如实报告误差很大，NEES 依然会是 2。准确度必须通过 RMSE 单独评估。

</details>

## 参考资料

**论文**

1. R. E. Kalman, [A New Approach to Linear Filtering and Prediction Problems](https://doi.org/10.1115/1.3662552), Journal of Basic Engineering, 1960<br>Kalman filter 的开山之作。
2. Y. Bar-Shalom, X.-R. Li, T. Kirubarajan, [Estimation with Applications to Tracking and Navigation](https://doi.org/10.1002/0471221279), Wiley, 2001<br>关于稳态增益以及 NEES、NIS 一致性检验的标准参考书。
3. Z. Chen, C. Heckman, S. Julier, N. Ahmed, [Weak in the NEES?: Auto-Tuning Kalman Filters with Bayesian Optimization](https://doi.org/10.23919/ICIF.2018.8454982), FUSION, 2018 ([免费预印本](https://arxiv.org/abs/1807.08855))<br>利用 NEES 检测并修正错误噪声参数的方法。

**延伸阅读**

- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)：从直觉出发循序渐进讲解卡尔曼滤波器的教材
