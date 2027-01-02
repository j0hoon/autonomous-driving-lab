<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ESKF

> **一句话总结**：用旋转矩阵直接积分姿态，Kalman filter 只估计附着在其旁边的微小误差。
>
> **名称含义**：ESKF = Error-State Kalman Filter，误差状态卡尔曼滤波器
>
> **缩写**：IMU（Inertial Measurement Unit，惯性测量单元） · GPS（Global Positioning System，全球定位系统） · NEES（Normalized Estimation Error Squared，归一化估计误差平方） · RMSE（Root Mean Square Error，均方根误差） · LiDAR（Light Detection and Ranging，激光雷达） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Kalman Filter](../01_kalman_filter/README.zh.md)、[EKF 与 UKF](../02_ekf_ukf/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 04_estimation/04_eskf/run.py`
>
> **亲自体验**：[可在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/eskf/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/04_estimation/04_eskf/README.md)

![ESKF 流程](../../assets/figures/eskf_loop.svg)

## 1. 直观理解

IMU 每秒给出 100 次加速度和角速度。数据平滑，但积分时间越长漂移越大。GPS 每秒只有 1 次，且每次会跳变约 1 m，但不会发生累积漂移。两者恰好互补。

难点在于三维姿态。旋转矩阵有 9 个数字，但自由度只有 3，因此直接相加或求平均后不再是旋转矩阵。Error-State Kalman Filter（ESKF）并不直接估计姿态，而是将 IMU 积分得到的姿态作为基准，只估计**相对于基准偏离了多少**。由于误差很小，它可以像普通的 3 维向量一样处理。

GPS 只提供位置信息。核心问题是：**只测量位置时，滤波器如何推断航向角与传感器零偏，又在什么情况下无法推断？**

![动态示例](results/animation.gif)

在第 60 s 时 GPS 中断。随着误差增大，滤波器认为的不确定度（圆圈与虚线）也随之扩大。

## 2. 问题定义

- **输入**：IMU 加速度与角速度（100 Hz）、GPS 位置（1 Hz）
- **输出**：位置、速度、姿态、两个传感器的零偏以及 15 维误差协方差
- **假设**：已知重力方向与大小，且 GPS 天线与 IMU 安装在同一位置

| 符号 | 含义 |
| --- | --- |
| $p, v, R$ | 基准位置、速度、姿态（车体 $\to$ 世界） |
| $b_a, b_g$ | 加速度计与陀螺仪零偏 |
| $\delta x$ | 误差状态 $(\delta p, \delta v, \delta\theta, \delta b_a, \delta b_g)$ |
| $a_m, \omega_m$ | IMU 测得的加速度与角速度 |
| $[a]_\times$ | 满足 $[a]_\times b = a \times b$ 的反对称矩阵 |
| $\mathbf{g}, g$ | 竖直向下的重力向量及其大小（9.81 m/s²） |
| $T$ | IMU 采样时间间隔（0.01 s） |

## 3. 公式推导

**第 1 步：积分基准状态。** 加速度计测量值中包含抵抗重力的支撑力，因此先旋转到世界坐标系，再加上重力。

$$
\dot{p} = v, \qquad \dot{v} = R(a_m - b_a) + \mathbf{g}, \qquad \dot{R} = R[\omega_m - b_g]_\times \qquad (1)
$$

**第 2 步：定义误差。** 只有姿态误差采用乘法而非加法。

$$
R_{true} = R \exp([\delta\theta]_\times) \approx R(I + [\delta\theta]_\times) \qquad (2)
$$

**第 3 步：推导误差运动方程。** 将式 (2) 代入式 (1)，并利用叉乘交换顺序变号的性质 $\delta\theta \times a = -a \times \delta\theta$，同时舍去误差之间的高阶乘积项。令 $a = a_m - b_a$、 $\omega = \omega_m - b_g$，可得

$$
\dot{\delta p} = \delta v, \qquad \dot{\delta v} = -R[a]_\times \delta\theta - R \delta b_a, \qquad \dot{\delta\theta} = -[\omega]_\times \delta\theta - \delta b_g \qquad (3)
$$

由于该式对误差是线性的，协方差直接用 Kalman filter 的预测公式计算。

**第 4 步：用 GPS 修正并注入。** 观测仅包含位置误差。将求得的 $\delta x$ 注入基准状态后，将误差重置为 0。姿态采用乘法更新，其余状态采用加法更新。

$$
\delta x = K(z - p), \qquad R \leftarrow R \exp([\delta\theta]_\times) \qquad (4)
$$

由于基准坐标系发生了改变，姿态误差的协方差也通过 $I - [\delta\theta]_\times/2$ 同步变换。

## 4. 分析与预测

**仅使用 IMU 时会漂移多远？** 对式 (3) 进行积分。倾斜角误差 $\alpha$ 会使一部分重力被误认为水平加速度，而陀螺仪零偏会让该倾斜角误差持续增大。

$$
e_{tilt} = \frac{g\alpha t^2}{2}, \qquad e_{accel} = \frac{b_a t^2}{2}, \qquad e_{gyro} = \frac{g b_g t^3}{6} \qquad (5)
$$

**哪些状态可观？** 加速度计测得的比力分为水平加速度和抵抗重力的竖直分量。若绕竖直轴存在航向角误差 $\delta\psi$，则只有水平分量会旋转到错误的方向。由此产生的速度误差变化率为

$$
|\dot{\delta v}| = a_h |\delta\psi| \qquad (6)
$$

其中 $a_h$ 为水平加速度。在匀速直行时 $a_h = 0$，因此即使航向角有误，也不会在位置上留下任何痕迹。

倾斜角因重力作用始终会留下痕迹，但加速度计零偏也会留下完全相同的痕迹。仅直行时只能观测到两者的叠加，因此倾斜角误差会停留在与零偏初始不确定度相对应的 $0.05/9.81$ rad，即 $0.29^\circ$ 附近。

> **预测**
> 1. 若 60 s 内没有 GPS，仅 0.01 deg/s 的陀螺仪零偏就会导致 62 m 的漂移。
> 2. 匀速直行时航向角误差不会减小，反而因陀螺仪零偏而增大；倾斜角误差停留在 $0.29^\circ$ 附近。沿 S 形行驶时两者都会减小。
> 3. 即使滤波器不知道航向角，它也会准确报出自己的未知程度，NEES 的平均值为 15。

## 5. 实现

以下代码是 [eskf.py](eskf.py) 中对式 (3) 进行离散化的部分。

```python
F = np.eye(15)
F[P, V] = dt * np.eye(3)
F[V, TH] = -self.R @ skew(a) * dt
F[V, BA] = -self.R * dt
F[TH, TH] = turn.T
F[TH, BG] = -dt * np.eye(3)
```

`P`、`V`、`TH`、`BA`、`BG` 分别是指向 15 维向量中每 3 个元素的 `slice`。公式中的每一块与代码中的每一行一一对应。

由于正负号极易写错，实验专门设计为可验证的形式：IMU 数值经过构造，使得离散积分能够精确还原真实轨迹。因此关闭噪声后，残留误差全部来自人为加入的初始或零偏误差，可直接与式 (5) 对比。

## 6. 实验

**条件**：10 m/s，GPS 噪声 1 m。初始标准差为位置 1 m、速度 0.5 m/s、姿态 $3^\circ$、加速度计零偏 0.05 m/s²、陀螺仪零偏 0.1 deg/s。6.1 节在无噪声条件下运行 1 次，其余实验各运行 60 次。完整表格见 [results/tables.md](results/tables.md)。

### 6.1 仅靠 IMU 行驶

![漂移](results/drift.png)

每次只开启一种误差源。单元格中的数值为“预测 / 实测”。

| 误差来源 | 10 s [m] | 30 s [m] | 60 s [m] |
| --- | ---: | ---: | ---: |
| 倾斜角 0.1 deg | 0.86 / 0.86 | 7.70 / 7.70 | 30.82 / 30.82 |
| 加速度计零偏 0.01 m/s² | 0.50 / 0.50 | 4.50 / 4.50 | 18.00 / 18.00 |
| 陀螺仪零偏 0.01 deg/s | 0.29 / 0.28 | 7.70 / 7.70 | 61.64 / 61.62 |

预测 1 成立。在这一量级下，前 30 s 内倾斜角误差占主导，之后陀螺仪零偏成为最大误差来源。

### 6.2 直行无法估计航向

![可观性](results/observability.png)

取 60 s 行驶中的最后 10 s 进行统计。

| 行驶轨迹 | 位置 RMSE（分轴）[m] | 航向角 RMSE [deg] | 滤波器认为的误差 [deg] | 倾斜角 RMSE [deg] | NEES（10 s 之后） |
| --- | ---: | ---: | ---: | ---: | ---: |
| 匀速直行 | 0.50 | 6.11 | 6.07 | 0.283 | 16.3 |
| S 形 | 0.52 | 1.18 | 1.18 | 0.173 | 16.3 |

预测 2 成立。在直行中，航向角误差从 $3^\circ$ 附近出发并超过 $6^\circ$，倾斜角误差为 $0.283^\circ$。然而**两种轨迹的位置误差几乎相同**。如果只看位置来判断滤波器是否工作正常，就会漏掉 $6^\circ$ 的航向偏差。

预测 3 只对了一半。滤波器对航向角未知程度的估计是准确的，但 NEES 并非 15，而是 16.3。在另一项 40 s S 形轨迹运行 80 次的测试中，NEES 为 $16.4 \pm 0.6$，因此很难归因于偶然波动。怀疑是式 (2) 和式 (3) 中舍去的二阶项导致了轻微过度自信，但尚未单独剥离验证。

### 6.3 当 GPS 中断时

沿 S 形行驶 60 s 后关闭 GPS。

| 中断时间 [s] | 水平位置 RMSE [m] | 滤波器认为的误差 [m] |
| ---: | ---: | ---: |
| 0 | 0.70 | 0.79 |
| 5 | 1.62 | 1.73 |
| 10 | 3.18 | 3.21 |
| 30 | 18.02 | 17.53 |
| 60 | 83.91 | 82.87 |

即使在 60 s 后，滤波器对其自身误差大小的估计偏差也仅约 1%。在此条件下，仅 5 s 误差就会接近 3.5 m 车道宽度的一半。想要通过隧道，需要轮速计或 LiDAR 等其他传感器。

**小结**：ESKF 能估计出什么，不仅取决于传感器，还取决于**车辆是如何运动的**。

## 7. 局限性

- **需要大致准确的初始姿态**：算法建立在误差很小的假设之上。若初始方向完全未知，需先使用 [Particle Filter](../03_particle_filter/README.zh.md) 等方法进行全局搜索。
- **不会剔除异常值**：遇到经建筑物反射的多径 GPS 信号时，估计会被拉偏。实际工程中，当新息相对协方差过大时会将其丢弃。
- **实验过于理想**：未包含传感器时间延迟、天线与 IMU 之间的杆臂偏移以及车身振动。

## 8. 思考题

1. 在直道上不变道，如何才能让滤波器估计出航向角？

<details><summary>答案</summary>

加速或踩刹车即可。式 (6) 中的 $a_h$ 只需是水平加速度，因此纵向加减速同样有效。并不是只有转弯才能提供航向信息。

</details>

2. 如果将陀螺仪换成零偏小 10 倍的器件，在没有 GPS 的情况下能坚持的时间会变成 10 倍吗？假设仅存在陀螺仪零偏。

<details><summary>答案</summary>

不会。在式 (5) 中误差与 $t^3$ 成正比，因此达到相同误差所需的时间变为 $10^{1/3} \approx 2.2$ 倍。

</details>

## 参考资料

**论文**

1. S. I. Roumeliotis, G. S. Sukhatme, G. A. Bekey, [Circumventing Dynamic Modeling: Evaluation of the Error-State Kalman Filter Applied to Mobile Robot Localization](https://doi.org/10.1109/ROBOT.1999.772597), ICRA, 1999<br>阐明为何使用惯性传感器推进状态并仅估计误差的机器人领域代表作。
2. S. Hong, M. H. Lee, H.-H. Chun, S.-H. Kwon, J. L. Speyer, [Observability of Error States in GPS/INS Integration](https://doi.org/10.1109/TVT.2004.841540), IEEE Transactions on Vehicular Technology, 2005<br>分析随车辆运动状态不同哪些误差可被观测，与 6.2 节直接对应。
3. J. Solà, [Quaternion Kinematics for the Error-State Kalman Filter](https://arxiv.org/abs/1711.02508), arXiv, 2017<br>从头推导所有公式的经典教程。

**延伸阅读**

- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)：ESKF 与 LiDAR SLAM 书籍的配套 C++ 代码
