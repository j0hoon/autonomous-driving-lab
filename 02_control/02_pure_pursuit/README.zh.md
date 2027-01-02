<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Pure Pursuit

> **一句话总结**：在前方路径上选取一个目标点，并控制车辆沿着经过该点的圆弧行驶。
>
> **名称解析**：Pure Pursuit = 纯追踪，意为单纯追随前方的目标点。
>
> **缩写说明**：RMS（Root Mean Square，均方根）· MPC（Model Predictive Control，模型预测控制） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[运动学自行车模型](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/02_pure_pursuit/run.py`
>
> **亲自体验**：[在浏览器中调参的交互式查看器](https://j0hoon.github.io/autonomous-driving-lab/pure_pursuit/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/02_pure_pursuit/README.md)

![Pure Pursuit 几何示意](../../assets/figures/pure_pursuit_geometry.svg)

## 1. 直观理解

开车时，我们不会盯着车轮正前方，而是会望向更远处来打方向盘。Pure Pursuit 也是如此：它在前方距离 $l_d$ 的路径上选取一个目标点，然后规划一条从当前位置平滑连接到该点的圆弧。

- 看得太近，车辆能迅速回到路径上，但方向盘会频繁摆动。
- 看得太远，行驶过程很平顺，但会在弯道处切弯（抄近道）。

![不同前瞻距离下的行驶表现](results/animation.gif)

这是以 10 m/s 驶过同一条 S 形道路的实时记录。橙色圆点为目标点，橙色曲线为待跟踪的圆弧。

本节的核心问题只有一个：**应该向前看多远？**

## 2. 问题定义

- **输入**：车辆状态 $(x, y, \theta)$、参考路径
- **输出**：前轮转向角 $\delta$
- **假设**：轮胎不发生侧滑（[运动学自行车模型](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md)）

| 符号 | 含义 |
| --- | --- |
| $l_d$ | 前瞻距离（lookahead distance） |
| $\alpha$ | 车辆航向与目标点方向之间的夹角 |
| $R, \kappa$ | 圆弧的半径与曲率， $\kappa = 1/R$ |
| $L$ | 轴距 |
| $e, \theta_e$ | 横向误差、航向角误差 |
| $\tau$ | 转向执行器的时间常数 |

## 3. 公式推导

**第 1 步：求圆弧的半径。** 由于圆弧在后轴处与车辆航向相切，弦长 $l_d$ 所对应的圆心角为 $2\alpha$。由弦长公式可得

$$
l_d = 2R \sin\alpha \quad\Rightarrow\quad \kappa = \frac{1}{R} = \frac{2\sin\alpha}{l_d} \qquad (1)
$$

**第 2 步：将曲率转换为转向角。** 在运动学自行车模型中有 $\tan\delta = L\kappa$，因此

$$
\delta = \arctan\left(\frac{2L\sin\alpha}{l_d}\right) \qquad (2)
$$

这就是 Pure Pursuit 算法的全部内容。

## 4. 分析与预测

假设在直道上误差较小，则有 $\alpha \approx -\theta_e - e/l_d$。将其代入式 (1) 可得

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = v\kappa = -\frac{2v}{l_d}\theta_e - \frac{2v}{l_d^2}e
$$

将两式合并，得到一个二阶系统：

$$
\ddot{e} + \frac{2v}{l_d}\dot{e} + \frac{2v^2}{l_d^2}e = 0, \qquad \omega_n = \frac{\sqrt{2} v}{l_d}, \quad \zeta = \frac{1}{\sqrt{2}} \qquad (3)
$$

无论 $l_d$ 取何值，阻尼比始终为 0.707。也就是说，**在理想车辆上，无论看得多近都不会变得不稳定。** 那么，实际驾驶中方向盘为什么会晃动呢？

答案是转向延迟。若转向角以时间常数 $\tau$ 响应指令，特征方程就会变为三阶：

$$
\tau s^3 + s^2 + \frac{2v}{l_d}s + \frac{2v^2}{l_d^2} = 0
$$

应用劳斯（Routh）判据，可得稳定条件为

$$
l_d > \tau v \qquad (4)
$$

由于控制指令会在一个控制周期 $T_c$ 内保持不变，还会额外引入平均 $T_c/2$ 的延迟。包含该延迟的稳定边界没有闭式解，但可以通过数值方法求得；当 $\tau = 0.2$ s、 $T_c = 0.05$ s 时，稳定条件变为 $l_d > 0.27v$。

> **预测**
> 1. 稳定边界与车速成正比。
> 2. 比例斜率不是 $\tau = 0.2$，而是计入控制周期后的 $0.27$。
> 3. 增大 $l_d$ 可以提高稳定性，但代价是跟踪误差变大。

## 5. 实现

核心逻辑就在 [pure_pursuit.py](pure_pursuit.py) 的四行代码中。

```python
dx, dy = goal_x - state.x, goal_y - state.y
alpha = np.arctan2(dy, dx) - state.yaw
curvature = 2.0 * np.sin(alpha) / np.hypot(dx, dy)          # 式 (1)
return 0.0, float(np.arctan(self.wheelbase * curvature))    # 式 (2)
```

目标点的选取方法为：从距离车辆最近的路径点出发向前搜索，直到距离首次达到或超过 $l_d$ 为止。必须从最近点开始往后找，才能避免选中车辆已经驶过的后方路径点。

## 6. 实验

**实验条件**：轴距 2.7 m， $\tau$ = 0.2 s，控制周期 0.05 s，恒定车速。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 稳定边界

![稳定边界](results/stability.png)

左图为从偏离路径 0.5 m 的初始状态出发的结果。在 $l_d$ = 1.5 m 时系统发散，随后受限于转向角速度和转向角上限，表现为持续的大幅振荡。

| v [m/s] | 预测：仅考虑转向延迟 [m] | 预测：计入控制周期 [m] | 实测 [m] |
| ---: | ---: | ---: | ---: |
| 5 | 1.00 | 1.35 | 1.31 |
| 10 | 2.00 | 2.70 | 2.61 |
| 15 | 3.00 | 4.06 | 4.01 |
| 20 | 4.00 | 5.41 | 5.31 |

预测 1 和预测 2 均得到验证。计入控制周期的预测值与实测值误差在约 4% 以内。如果忽略 0.05 s 的控制周期，所需前瞻距离会被低估约 26%。

### 6.2 跟踪性能

![跟踪性能](results/tracking.png)

v = 10 m/s 时的实验结果如下：

| 场景 | $l_d$ [m] | 横向误差 RMS [m] | 最大横向误差 [m] | 转向角速度 RMS [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| 变道 | 3 | 0.007 | 0.020 | 1.86 |
| 变道 | 5 | 0.007 | 0.021 | 1.19 |
| 变道 | 20 | 0.181 | 0.500 | 0.33 |
| S 形弯道 | 3 | 0.010 | 0.036 | 2.45 |
| S 形弯道 | 5 | 0.010 | 0.055 | 1.34 |
| S 形弯道 | 20 | 0.389 | 0.580 | 0.94 |

预测 3 在 $l_d$ = 5 m 及以上时成立。而在 3 m 时，RMS 误差相比 5 m 并没有减小，转向角速度反而增大到 1.6~1.8 倍。这是因为 3 m 已接近稳定边界（2.6 m），增大的振荡抵消了缩短前瞻距离带来的跟踪收益。

**小结**：由于稳定边界与车速成正比， $l_d$ 也应随车速按比例增大。在本实验条件下，取稳定边界约 2 倍的 $l_d \approx 0.5v$ 是一个不错的起点。

## 7. 局限性

- **切弯**：只看前方单个目标点，忽略了当前位置与目标点之间的路径形状。
- **高速下不准确**：未考虑轮胎侧滑。由于本实验中的车辆模型同样不会侧滑，因此无法在此验证实际高速行驶性能。
- **无法处理约束**：无法直接约束转向极限或乘坐舒适性。该问题将在后续的 MPC 中解决。

## 8. 思考题

1. 一辆转向延迟为 $\tau$ = 0.4 s 的车辆以 20 m/s 行驶。忽略控制周期时， $l_d$ 至少应为多少？

<details><summary>答案</summary>

由式 (4) 可得 $l_d > \tau v = 8$ m。若存在控制周期延迟，则需更大。

</details>

2. 在式 (3) 中 $\zeta$ 与 $l_d$ 无关，为什么增大 $l_d$ 后行驶会更平顺？

<details><summary>答案</summary>

因为 $\omega_n = \sqrt{2}v/l_d$ 变小，系统本身的响应变慢了。此外，响应越慢，转向延迟带来的影响也越小。

</details>

## 参考资料

**论文**

1. R. C. Coulter, [Implementation of the Pure Pursuit Path Tracking Algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/), CMU-RI-TR-92-01, 1992<br>简明总结几何推导与前瞻距离影响的经典文献。
2. A. Ollero, G. Heredia, [Stability Analysis of Mobile Robot Path Tracking](https://doi.org/10.1109/IROS.1995.525925), IROS, 1995<br>研究前瞻距离、速度与延迟对稳定边界的影响，与第 6.1 节直接相关。
3. S. Macenski, S. Singh, F. Martín, J. Ginés, [Regulated Pure Pursuit for Robot Path Tracking](https://doi.org/10.1007/s10514-023-10097-6), Autonomous Robots, 2023（[免费预印本](https://arxiv.org/abs/2305.20026)）<br>根据曲率和障碍物动态调节速度的改进方法。

**延伸阅读**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的 Pure Pursuit 示例
