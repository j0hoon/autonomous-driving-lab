<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 坐标变换与 Frenet 坐标系

> **一句话总结**：不以地图中的 $(x, y)$ 表示车辆位置，而是用“沿道路行驶了多远，以及偏离道路多远”来描述。
>
> **名称由来**：Frenet = 提出沿曲线运动坐标系的数学家 Jean Frédéric Frenet 的名字
>
> **缩写**：LQR（Linear Quadratic Regulator，线性二次调节器） · MPC（Model Predictive Control，模型预测控制）
>
> **前置阅读**：无 · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 00_foundations/01_frenet/run.py`
>
> **亲自体验**：[可在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/frenet/?lang=zh)

![Frenet 坐标系](../../assets/figures/frenet_frame.svg)

## 1. 直观理解

只说“车辆位于坐标 $(132.4, 58.1)$”，无法判断它开得好不好。但如果说“从起点沿路行驶了 80 m，向车道中心左侧偏离了 0.3 m”，就能立刻明白。第二种表达方式就是 Frenet 坐标。

- $s$：沿道路行驶的距离
- $d$：偏离道路的横向距离（左侧为正）

在 $(s, d)$ 坐标系下，弯曲的道路也会变成一条直线，从而让控制与规划变得简单得多。不过有一点需要确认：**把道路“拉直”要付出什么代价？**

![动态示例](results/animation.gif)

即使以相同的速度并排行驶，处于弯道内侧的车辆其 $s$ 增长最快。

## 2. 问题定义

- **输入**：车辆位置 $\mathbf{p} = (x, y)$，航向角 $\theta$，参考路径 $\mathbf{r}(s)$
- **输出**： $s$， $d$，航向误差 $\theta_e$
- **假设**：路径光滑，且车辆到路径的距离小于路径曲率半径（ $\kappa d < 1$）

| 符号 | 含义 |
| --- | --- |
| $\mathbf{r}(s)$ | 参考路径上的点 |
| $\theta_r$ | 路径的切线方向角 |
| $\mathbf{t}, \mathbf{n}$ | 路径的单位切向量与指向左侧的单位法向量 |
| $\kappa$ | 路径曲率，左转为正 |
| $\theta_e$ | 航向误差， $\theta - \theta_r$ |
| $h$ | 路径点之间的间距 |

控制章节中的横向误差 $e$ 与这里的 $d$ 是同一个量。

## 3. 公式推导

**第 1 步：将坐标轴放到道路上。** 切向量和法向量由路径的航向角决定。

$$
\mathbf{t} = \begin{bmatrix} \cos\theta_r \\
\sin\theta_r \end{bmatrix}, \qquad
\mathbf{n} = \begin{bmatrix} -\sin\theta_r \\
\cos\theta_r \end{bmatrix} \qquad (1)
$$

**第 2 步：分解位置。** 在距离车辆最近的路径点处，从该点指向车辆的向量与切线垂直，因此只剩下法向分量。

$$
\mathbf{p} = \mathbf{r}(s) + d\mathbf{n}(s), \qquad d = \mathbf{n}^T(\mathbf{p} - \mathbf{r}(s)) \qquad (2)
$$

左侧式子同时也是将 $(s, d)$ 转换回 $(x, y)$ 的公式。

**第 3 步：寻找最近点。** 将垂直条件写成方程，并用牛顿法求解。

$$
f(s) = \mathbf{t}^T(\mathbf{p} - \mathbf{r}(s)) = 0, \qquad s \leftarrow s + \frac{f(s)}{1 - \kappa d} \qquad (3)
$$

分母通过对 $f$ 求导得到。沿路径前进时坐标轴会随之旋转，因此 $\mathbf{t}' = \kappa\mathbf{n}$、 $\mathbf{n}' = -\kappa\mathbf{t}$，从而有 $f'(s) = -(1 - \kappa d)$。

**第 4 步：变换速度。** 对式 (2) 关于时间求导。

$$
\dot{\mathbf{p}} = (1 - \kappa d)\dot{s}\mathbf{t} + \dot{d}\mathbf{n} \qquad (4)
$$

由于车辆速度相对于路径倾斜了 $\theta_e$，其切向分量为 $v\cos\theta_e$，法向分量为 $v\sin\theta_e$。

$$
\dot{s} = \frac{v\cos\theta_e}{1 - \kappa d}, \qquad
\dot{d} = v\sin\theta_e, \qquad
\dot{\theta}_e = \frac{v}{L}\tan\delta - \kappa\dot{s} \qquad (5)
$$

最后一个式子是用[车辆的角速度](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md)减去路径的角速度。当 $d$、 $\theta_e$、 $\delta$ 较小时，式 (5) 简化为 $\dot{d} = v\theta_e$， $\dot{\theta}_e = v\delta/L - v\kappa$。这正是 [LQR](../../02_control/04_lqr/README.zh.md) 与 [MPC](../../02_control/05_mpc/README.zh.md) 所使用的模型。

## 4. 分析与预测

实际路径是间距为 $h$ 的离散点序列。以半径为 $R$ 的圆为例，不同计算方法得到的 $s$ 最大误差不同。

$$
\text{最近点：} \frac{h}{2}, \qquad \text{弦投影：} \frac{|d|h}{2R} \qquad (6)
$$

最近点法忽略了路径点之间的位置；弦投影将位置投影到相邻路径点连接的线段上，线段方向与真实切线最多相差 $h/(2R)$，而这一偏差会被距离 $d$ 放大。

此外，式 (3) 和式 (5) 中都含有 $1 - \kappa d$。当车辆接近曲率中心时，这一项会趋近于 0。

$$
\Delta s = \frac{\Delta p}{1 - \kappa d} \qquad (7)
$$

> **预测**
> 1. $s$ 的最大误差在最近点法中为 $h/2$，在弦投影中为 $|d|h/(2R)$。
> 2. 在弯道内侧与路径平行行驶时， $s$ 的增长速度会快于车辆实际速度。
> 3. 越靠近曲率中心，位置上的微小噪声就会在 $s$ 上按式 (7) 的倍数被放大。

## 5. 实现

核心代码位于 [frenet.py](frenet.py)。从最近路径点出发迭代求解式 (3)。

```python
along = np.cos(yaw) * (x - rx) + np.sin(yaw) * (y - ry)                  # f(s)
d = -np.sin(yaw) * (x - rx) + np.cos(yaw) * (y - ry)                     # 式 (2)
s += along / (1.0 - np.interp(s, path.s, path.curvature) * d)            # 式 (3)
```

逆变换直接使用式 (2) 的左侧公式。

```python
return float(x - d * np.sin(yaw)), float(y + d * np.cos(yaw))
```

## 6. 实验

实验采用已知解析真值的圆形路径。完整表格见 [results/tables.md](results/tables.md)。

### 6.1 应该选用哪种投影方法

![路径点间距与误差](results/spacing.png)

**条件**：R = 50 m，d = 5 m，在 2000 个随机位置上的最大误差

| h [m] | 最近点 预测 / 实测 [m] | 弦投影 预测 / 实测 [m] | Newton 实测 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.050 / 0.050 | 0.005 / 0.005 | 7.1e-09 |
| 0.5 | 0.250 / 0.250 | 0.025 / 0.025 | 8.9e-07 |
| 2 | 1.000 / 1.000 | 0.100 / 0.100 | 5.7e-05 |

预测 1 成立。控制章节的代码使用了最简单的最近点法：因为路径点间距为 0.1 m， $s$ 的误差不超过 5 cm，而且控制器使用的横向误差 $d$ 对 $s$ 的误差远没有那么敏感。

### 6.2 内侧车道更快

**条件**：R = 20 m 的左转弯道，v = 10 m/s，沿路径平行行驶

| d [m] | 预测 $\dot{s}$ [m/s] | 实测 $\dot{s}$ [m/s] |
| ---: | ---: | ---: |
| -10 | 6.67 | 6.67 |
| 0 | 10.00 | 10.00 |
| 10 | 20.00 | 20.00 |
| 15 | 40.00 | 40.00 |

预测 2 成立。车速表始终显示 10 m/s，但 $\dot{s}$ 最高可达 4 倍。在 Frenet 坐标系中做规划时，切不可将 $\dot{s}$ 误当作车辆的实际速度。

### 6.3 坐标在曲率中心处崩溃

**条件**：R = 20 m，h = 0.1 m，将位置向任意方向移动 1 cm 时 $s$ 的最大变化量

| d [m] | 预测 [m] | Newton 实测 [m] | 弦投影 实测 [m] |
| ---: | ---: | ---: | ---: |
| 0 | 0.010 | 0.010 | 0.010 |
| 10 | 0.020 | 0.020 | 0.060 |
| 18 | 0.100 | 0.100 | 0.190 |
| 19.9 | 2.000 | 2.003 | 2.100 |

Newton 法与预测 3 一致。在距离曲率中心仅 10 cm 处，1 cm 的定位噪声在 $s$ 上会变成 2 m。

弦投影变化更大的原因在于线段的折角处。在弯道内侧，相邻两条线段的投影并不连续衔接，因此在经过折点时 $s$ 会跳变约 $|d|h/R$（在 d = 10 m 时为 0.05 m）。这不是传感器噪声，而是**计算方法本身造成的跳变**，因此当通过对 $s$ 求导来计算速度时尤为危险。

**小结**：拉直道路的代价是 $1 - \kappa d$。在靠近路径处几乎没有代价，但越深入急弯内侧，这个代价就越高。

## 7. 局限性

- **越过曲率中心后无法使用**：当 $\kappa d \geq 1$ 时，式 (3) 的解不再是距离最近的点。
- **自相接近的路径**：在 U 形弯或交叉路口，可能存在多个最近点。工程上通常只在上一时刻的 $s$ 附近局部搜索。
- **路径粗糙会导致结果粗糙**： $\theta_r$ 和 $\kappa$ 分别是路径的一阶和二阶导数。地图点若存在轻微抖动， $\kappa$ 的抖动会被显著放大。平滑路径需要使用[最小二乘法](../02_least_squares_qp/README.zh.md)。

## 8. 思考题

1. 在半径为 30 m 的右转路径上，车辆位于路径左侧 3 m 处并与路径平行行驶。此时 $\dot{s}$ 比车辆实际速度更快还是更慢？

<details><summary>答案</summary>

更慢。因为是右转，所以 $\kappa = -1/30$ 且 $d = 3$。因此 $1 - \kappa d = 1.1$，可得 $\dot{s} = v/1.1$。在外侧车道行驶时，经过相同的道路弧段需要走更长的距离。

</details>

2. 在直线道路上，上述三种投影方法中应该使用哪一种？

<details><summary>答案</summary>

使用弦投影就足够了。在直线上 $R \to \infty$，式 (6) 中的误差为 0；而最近点法即使在直线上也会留下 $h/2$ 的误差。

</details>

## 参考资料

**论文**

1. A. Micaelli, C. Samson, [Trajectory Tracking for Unicycle-Type and Two-Steering-Wheels Mobile Robots](https://inria.hal.science/inria-00074575), INRIA RR-2097, 1993<br>在以投影点为基准的运动学方程中推导出 $1 - \kappa d$ 项的过程。
2. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>将 Frenet 坐标应用于道路行驶规划的代表性论文，其中也包含转回笛卡尔坐标的公式。
3. R. Reiter, A. Nurkanović, J. Frey, M. Diehl, [Frenet-Cartesian Model Representations for Automotive Obstacle Avoidance within Nonlinear MPC](https://doi.org/10.1016/j.ejcon.2023.100847), European Journal of Control, 2023 ([预印本](https://arxiv.org/abs/2212.13115))<br>对两种坐标系表示方法优缺点的对比。

**延伸阅读**

- [chhRobotics](https://github.com/CHH3213/chhRobotics) 中的坐标变换整理
