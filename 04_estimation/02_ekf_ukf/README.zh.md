<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# EKF 与 UKF

> **一句话总结**：面对非线性模型，EKF 用切线代替原函数，UKF 则挑选几个代表点直接穿过原函数。
>
> **全称**：EKF = Extended Kalman Filter（扩展卡尔曼滤波器） · UKF = Unscented Kalman Filter（无迹卡尔曼滤波器）
>
> **缩写**：NEES（Normalized Estimation Error Squared，归一化估计误差平方） · ESKF（Error-State Kalman Filter，误差状态卡尔曼滤波器） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Kalman Filter](../01_kalman_filter/README.zh.md)、[Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 04_estimation/02_ekf_ukf/run.py`
>
> **动手试试**：[在浏览器中调参的交互式查看器](https://j0hoon.github.io/autonomous-driving-lab/ekf_ukf/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/04_estimation/02_ekf_ukf/README.md)

![非线性变换](../../assets/figures/unscented_transform.svg)

## 1. 直观理解

车辆运动模型里包含 $\cos\theta$，到路标的距离里包含平方根。高斯分布经过这样的函数后会像香蕉一样弯曲，不再是高斯分布。

这里有两种折中办法。**EKF** 在当前估计处画一条切线，并把这条直线当作真实函数来计算。**UKF** 挑选几个能够代表分布的点，让它们直接穿过真实函数，再统计输出点的均值和协方差。

核心问题是：**什么时候切线就够用了，什么时候会不够用？**

![动态示例](results/animation.gif)

两者从同一个错误位置出发。灰色车是真实车辆。EKF 在偏离数米时依然过于自信，导致 NEES 急剧飙升。

## 2. 问题定义

- **输入**：速度和转向角指令，到已知位置路标的距离与方位角
- **输出**：车辆位姿 $(x, y, \theta)$ 的估计值与协方差
- **假设**：噪声服从高斯分布，且已知当前观测的是哪个路标

| 符号 | 含义 |
| --- | --- |
| $f, h$ | 非线性运动模型与观测模型 |
| $F, H$ | 在当前估计处对 $f$ 和 $h$ 求导得到的雅可比矩阵 |
| $\mathcal{X}_i, W_i$ | 第 $i$ 个 sigma 点与权重 |
| $n, \kappa$ | 状态维度、控制点分布离散程度的参数 |
| $r$ | 到路标的距离 |
| $\sigma_p$ | 车辆位置的标准差 |
| $\sigma_r, \sigma_b$ | 距离噪声（0.3 m）、方位角噪声（ $2^\circ$） |

## 3. 公式推导

**第 1 步：写出模型。** 运动采用自行车模型（bicycle model），观测是到路标 $(m_x, m_y)$ 的距离和方位角。

$$
h(x) = \begin{bmatrix} \sqrt{(m_x - x)^2 + (m_y - y)^2} \\
\text{atan2}(m_y - y, m_x - x) - \theta \end{bmatrix} \qquad (1)
$$

**第 2 步：EKF——替换为切线。** 记 $\Delta x = m_x - x$、 $\Delta y = m_y - y$，则

$$
H = \begin{bmatrix} -\Delta x/r & -\Delta y/r & 0 \\
\Delta y/r^2 & -\Delta x/r^2 & -1 \end{bmatrix} \qquad (2)
$$

均值用真实函数 $f, h$ 计算，只有协方差和增益才使用 $F$ 和 $H$。其余步骤与卡尔曼滤波器相同。

**第 3 步：UKF——选取代表点。** 包括均值点，以及沿协方差平方根向两侧展开的 $2n$ 个点。

$$
\mathcal{X}_0 = \hat{x}, \qquad \mathcal{X}_{\pm i} = \hat{x} \pm \left(\sqrt{(n + \kappa)P}\right)_i, \qquad W_0 = \frac{\kappa}{n + \kappa}, \qquad W_i = \frac{1}{2(n + \kappa)} \qquad (3)
$$

这些点的加权均值和协方差恰好就是 $\hat{x}$ 和 $P$。

**第 4 步：通过变换并重新统计。** 将所有点代入 $h$，计算输出均值 $\bar{z}$、协方差 $S$ 以及与状态的互协方差 $C$。

$$
K = CS^{-1}, \qquad \hat{x}^+ = \hat{x} + K(z - \bar{z}), \qquad P^+ = P - KSK^T \qquad (4)
$$

整个过程不需要求导。

## 4. 分析与预测

**单次变换的误差。** 当距离为 $r$、方位角标准差为 $\sigma$ 时， $r\cos\theta$ 的均值可以精确求出：

$$
E[r\cos\theta] = r e^{-\sigma^2/2} \approx r\left(1 - \frac{\sigma^2}{2} + \frac{\sigma^4}{8}\right) \qquad (5)
$$

无论 $\sigma$ 多大，EKF 给出的答案都是 $r$。若在 UKF 中取 $n + \kappa = 3$，则结果为 $r(2 + \cos(\sqrt{3}\sigma))/3$，展开后与式 (5) 的前三项完全一致。

**切线失效的边界。** 当位置存在 $\sigma_p$ 的不确定度时，切线丢掉的二阶项量级在距离上约为 $\sigma_p^2/2r$，在方位角上约为 $(\sigma_p/r)^2$。一旦它大于传感器噪声，滤波器就会以为自己获得了并不存在的信息。因此安全范围是

$$
\sigma_p < \sqrt{2r\sigma_r}, \qquad \sigma_p < r\sqrt{\sigma_b} \qquad (6)
$$

航向角 $\theta$ 在式 (1) 中是直接线性相加的，因此不会出现在这一条件里。

> **预测**
> 1. 当方位角不确定度为 $30^\circ$ 时，EKF 的均值偏差会达到 15%，而 UKF 的偏差不到 0.1%。
> 2. 由于到第一个路标的距离是 25 m，当初始位置误差超过约 3.9 m 时，EKF 就会开始过度自信。
> 3. 即使位置精度已经达到 0.1 m，当车辆从距离路标 0.5 m 以内经过时，EKF 仍会再次变得过度自信。

## 5. 实现

两个滤波器都在 [filters.py](filters.py) 中实现。UKF 的更新步骤如下：

```python
points, weights = sigma_points(x, P)                                # 式 (3)
offsets = measure(points, landmark) - center
offsets[:, 1] = wrap_angle(offsets[:, 1])
mean = weights @ offsets
spread = offsets - mean
S = (weights * spread.T) @ spread + R
cross = (weights * (points - x).T) @ spread                         # 式 (4) 中的 C
```

角度不能直接求平均，否则 $179^\circ$ 和 $-179^\circ$ 的平均会变成 $0^\circ$。因此先计算与参考测量 `center` 的差值并做角度卷绕（wrap），然后再求平均。

## 6. 实验

**条件**：以 3 m/s 行驶 30 秒，每 0.1 秒轮流观测 3 个路标中的一个，初始航向角标准差为 $30^\circ$，重复 100 次。完整表格见 [results/tables.md](results/tables.md)。

### 6.1 单次变换

![单次变换](results/transform.png)

| 方位角标准差 [deg] | 精确均值 [m] | EKF [m] | UKF [m] |
| ---: | ---: | ---: | ---: |
| 5 | 19.924 | 20.000 | 19.924 |
| 10 | 19.698 | 20.000 | 19.698 |
| 30 | 17.438 | 20.000 | 17.441 |
| 60 | 11.558 | 20.000 | 11.729 |

预测 1 成立。

### 6.2 行驶过程中的一致性

![NEES](results/nees.png)

NEES 为 3 表示估计一致，对应的中位数为 2.37。

| 初始位置标准差 [m] | EKF：前 2 秒中位数 | EKF：均值 | UKF：前 2 秒中位数 | UKF：均值 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 2.22 | 2.8 | 2.22 | 2.7 |
| 2 | 2.23 | 2.8 | 2.22 | 2.8 |
| 5 | 2.53 | 5.7 | 2.20 | 3.3 |
| 10 | 4.52 | 79.9 | 2.27 | 4.5 |
| 20 | 29.01 | 6900.8 | 2.55 | 64.5 |

预测 2 成立。EKF 的均值在 2 m 与 5 m 之间开始增大，而式 (6) 给出的边界正是 3.9 m。UKF 在 20 m 时也会崩溃，因为此时分布弯曲得太厉害，7 个点已经不足以代表它。

**24 秒处的突然尖峰。** 图中 EKF 的 NEES 在第 24 秒突然飙升到 78。在无噪声轨迹上，这正是车辆从第三个路标旁 0.29 m 处驶过的时刻。虽然此时位置已知到 0.1 m，但 $\sigma_p/r$ 变得很大，导致切线近似失效。预测 3 成立。而 UKF 在同一时刻几乎没有波动。

这种现象只体现在均值里，而在中位数中看不出来，因为 100 次试验中只有少数几次会出现大幅度错误。这类失效仅靠几次试车很难发现。

### 6.3 那么总是该用 UKF 吗

最后 5 秒的位置误差中位数在两个滤波器上完全相同，均为 0.098 m。计算耗时方面，EKF 为 0.11 ms，UKF 为 0.18 ms。在满足式 (6) 的范围内，使用 UKF 并没有额外收益。

**总结**：切线是否够用，并不取决于非线性函数本身长什么样，而取决于**不确定度相对于曲率有多大**。

## 7. 局限性

- **两者都是单峰的**：如果存在两个可能的位置，它们会输出两者的中间位置。此时需要 [Particle Filter](../03_particle_filter/README.zh.md)。
- **把航向角当作普通实数处理**：这种方法无法推广到三维姿态。这一问题由 [ESKF](../04_eskf/README.zh.md) 来解决。
- **过度自信不会自动恢复**：EKF 一旦把协方差缩得太小，就会忽略新的观测。在 10 m 实验中，它花了 10 秒才恢复正常。

## 8. 思考题

1. 如果路标距离车辆 200 m，EKF 能容忍多大的初始位置误差？

<details><summary>答案</summary>

由式 (6)，距离条件给出 $\sqrt{2 \times 200 \times 0.3} \approx 11$ m，方位角条件给出 $200\sqrt{0.035} \approx 37$ m。取较小值 11 m 作为上限。距离越远，切线近似越准确。

</details>

2. 如果把测距传感器换成精度高 10 倍的型号，EKF 会变得更安全吗？

<details><summary>答案</summary>

不会。当 $\sigma_r$ 变小时，式 (6) 的上限也会缩小为原来的 $1/\sqrt{10}$。传感器越精密，噪声就越无法掩盖线性化误差。

</details>

## 参考资料

**论文**

1. G. L. Smith, S. F. Schmidt, L. A. McGee, [Application of Statistical Filter Theory to the Optimal Estimation of Position and Velocity on Board a Circumlunar Vehicle](https://ntrs.nasa.gov/citations/19620006857), NASA TR R-135, 1962<br>源自月球探测导航的 EKF 早期原始文献。
2. S. J. Julier, J. K. Uhlmann, [New Extension of the Kalman Filter to Nonlinear Systems](https://doi.org/10.1117/12.280797), SPIE Proceedings 3068, 1997<br>用代表点替代切线的 UKF 早期原始文献。
3. S. J. Julier, J. K. Uhlmann, [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141), Proceedings of the IEEE, 2004<br>以极坐标变换为例解释了切线带来的偏差，与第 6.1 节直接相关。

**延伸阅读**

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的定位（Localization）示例
