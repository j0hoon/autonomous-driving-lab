<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 动态自行车模型与轮胎

> **一句话总结**：引入轮胎通过滑移产生侧向力的物理特性，计算高速行驶时的车辆运动。
>
> **缩写**：CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Kinematic Bicycle Model](../01_kinematic_bicycle/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 01_vehicle_models/02_dynamic_bicycle/run.py`
>
> **在线体验**：[在浏览器中调参的可视化工具](https://j0hoon.github.io/autonomous-driving-lab/dynamic_bicycle/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/01_vehicle_models/02_dynamic_bicycle/README.md)

![Dynamic bicycle model](../../assets/figures/dynamic_bicycle.svg)

图中的角度和矢量长度为了便于观察做了夸大处理。

## 1. 直观理解

车辆转弯时需要侧向推力，而这种力只能来自轮胎。由于轮胎是橡胶制成的，**必须发生轻微扭转才能产生力**。也就是说，车轮指向的方向与实际运动的方向之间会出现微小偏差。这个角度称为侧偏角（slip angle）。

低速行驶时，所需的侧向力很小，侧偏角几乎可以忽略。高速行驶时，所需的力增大，侧偏角随之变大，最终达到轮胎无法继续增大侧向力的极限。这里我们想弄清楚的问题只有一个：**Kinematic 模型在多大范围内仍然可信？**

![动态示例](results/animation.gif)

相同的车速与转向角下，Kinematic 模型画出了一个需要超过摩擦极限才能维持的圆，而加入轮胎后的模型转弯半径则大得多。

## 2. 问题定义

- **输入**：前轮转向角 $\delta$，纵向速度 $v_x$（恒定）
- **输出**：横向速度 $v_y$、横摆角速度 $r$ 的变化
- **假设**：纵向速度恒定，前后轴载荷与静止状态相同，无左右载荷转移

| 符号 | 含义 | 数值 |
| --- | --- | ---: |
| $m$ | 质量 | 1500 kg |
| $I_z$ | 横摆转动惯量 | 2500 kg m² |
| $l_f, l_r$ | 质心到前、后轴的距离 | 1.2, 1.5 m |
| $C_f, C_r$ | 前、后轴的侧偏刚度 | 90, 100 kN/rad |
| $\mu$ | 摩擦系数 | 0.9 |
| $\alpha_f, \alpha_r$ | 侧偏角，从车轮朝向到速度方向的夹角 | |
| $F_{yf}, F_{yr}$ | 前、后轮胎的侧向力，向左为正 | |
| $r$ | 横摆角速度 $\dot{\theta}$ | |

参考点不是后轴而是**质心**，这一点与 kinematic 模型不同。

## 3. 公式推导

**第 1 步：写出侧向力与横摆旋转的运动方程。** 由于是在随车身一起旋转的坐标系中观察，因此多出了 $v_x r$ 项。

$$
m(\dot{v}_y + v_x r) = F_{yf}\cos\delta + F_{yr}, \qquad
I_z\dot{r} = l_f F_{yf}\cos\delta - l_r F_{yr} \qquad (1)
$$

**第 2 步：求侧偏角。** 由于车辆在旋转，前轮会额外向左运动 $l_f r$，后轮会额外向右运动 $l_r r$。

$$
\alpha_f = \arctan\frac{v_y + l_f r}{v_x} - \delta, \qquad
\alpha_r = \arctan\frac{v_y - l_r r}{v_x} \qquad (2)
$$

**第 3 步：将侧偏角转化为力。** 在小角度范围内两者成正比。

$$
F_y = -C\alpha \qquad (3)
$$

左转时侧偏角为负，因此力指向左侧。

**第 4 步：引入摩擦极限。** 实际轮胎的力不能超过摩擦系数与垂向载荷 $F_z$ 的乘积。简化后的魔术公式（magic formula）是一条初始斜率与式 (3) 相同、最大值为 $\mu F_z$ 的曲线。

$$
F_y = -D\sin\left(c_s\arctan\left(\frac{C}{c_s D}\alpha\right)\right), \qquad D = \mu F_z, \quad c_s = 1.3 \qquad (4)
$$

## 4. 分析与预测

在**稳态转向**中， $\dot{v}_y = \dot{r} = 0$。由式 (1) 决定了前后轮胎各自承担的侧向力，代入式 (2) 和式 (3) 即可得到所需的转向角。

$$
\delta = \frac{L}{v_x}r + K v_x r, \qquad K = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right) \qquad (5)
$$

第一项来自 kinematic 模型，第二项则是轮胎的贡献。 $K$ 称为不足转向梯度（understeer gradient）。整理可得

$$
r = \frac{v_x\delta}{L + K v_x^2}, \qquad \frac{r_{kin}}{r} = 1 + \frac{K v_x^2}{L} \qquad (6)
$$

也就是说，kinematic 模型会按 $K v_x^2/L$ 的比例高估旋转角速度，且该比例随**速度的平方**增长。对于这辆车， $K = 0.00259$ s²/m，因此误差超过 10% 的车速为

$$
v_x = \sqrt{\frac{0.1L}{K}} \approx 10.2 \text{ m/s} \qquad (7)
$$

横向加速度还存在绝对上限。即使把前后两个轮胎的力全部加起来也不能超过 $\mu mg$，因此 $a_y \leq \mu g = 8.83$ m/s²。

> **预测**
> 1. 在小转向角下，稳态横摆角速度遵循式 (6)。
> 2. Kinematic 模型的误差在约 10 m/s 时为 10%，在 20 m/s 时则为其 4 倍。
> 3. 即使增大转向角，横向加速度也无法超过 8.83 m/s²。线性轮胎模型并不知道这一极限。

## 5. 实现

核心代码位于 [dynamic_bicycle.py](dynamic_bicycle.py)。可以将轮胎模型作为函数传入，从而灵活替换。

```python
front_slip = np.arctan2(vy + params.front * yaw_rate, vx) - steer          # 式 (2)
rear_slip = np.arctan2(vy - params.rear * yaw_rate, vx)

peak = params.friction * load                                              # 式 (4)
return -peak * np.sin(params.shape * np.arctan(stiffness / (params.shape * peak) * slip))
```

数值积分采用在[上一主题](../01_kinematic_bicycle/README.zh.md)中验证过的中点法，步长为 0.001 s。

## 6. 实验

固定转向角，测量 8 秒后的稳态响应。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 速度与 Kinematic 模型的误差

![速度的影响](results/speed.png)

**条件**：转向角 0.5 deg，magic formula

| v [m/s] | Kinematic [deg/s] | 预测 [deg/s] | 实测 [deg/s] | Kinematic 高估比例 [%] |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 0.93 | 0.90 | 0.90 | 2.4 |
| 10 | 1.85 | 1.69 | 1.69 | 9.6 |
| 20 | 3.70 | 2.68 | 2.67 | 38.6 |
| 30 | 5.56 | 2.98 | 2.96 | 87.4 |

预测 1 和预测 2 得到了验证。在 30 m/s 时实测值略偏小，是因为随着侧向力增大，magic formula 逐渐偏离线性区间。

右图展示了另一个差异。Kinematic 模型在转动方向盘的瞬间即开始旋转，而实际中需要一定时间来建立轮胎力并带动车身旋转。在 30 m/s 时，横摆角速度会先超过稳态值，然后再回落。

### 6.2 摩擦极限

![摩擦极限](results/grip.png)

**条件**：v = 15 m/s，转向角从 1 deg 变化到 10 deg

| 转向角 [deg] | Kinematic [m/s²] | 线性轮胎 [m/s²] | Magic formula [m/s²] |
| ---: | ---: | ---: | ---: |
| 2 | 2.91 | 2.39 | 2.38 |
| 4 | 5.83 | 4.78 | 4.67 |
| 6 | 8.76 | 7.15 | 6.72 |
| 10 | 14.69 | 11.86 | 8.49 |

预测 3 得到了验证。在 10 deg 时，kinematic 模型和线性轮胎模型都给出了物理上不可能达到的数值。在 4 deg 以内，线性轮胎模型的误差不超过 3%，因此对于日常驾驶而言线性模型已经足够。

### 6.3 控制章节的结果在多大范围内有效

控制章节的默认车速为 10 m/s。根据式 (7)，这正是该车辆中 kinematic 模型误差达到 10% 的边界。

- 在不超过默认车速的范围内，原有结论大体成立。反馈控制会补足转向不足的部分，但基于曲率计算的前馈会偏小约 10%。
- 更高车速下的实验，应理解为**在轮胎不发生滑移的理想世界中的对比**。

这一判断基于理论计算，尚未进行将控制器直接接入动态模型的实验。

**总结**：判断 kinematic 模型是否可信，取决于车速与横向加速度。车速慢且转向平缓时足够准确；车速快时按式 (6) 产生偏差；转向急剧时则会受摩擦极限约束而失真。

## 7. 局限性

- **无法用于低速**：式 (2) 需要除以 $v_x$，因此在接近静止时计算会变得不稳定。低速时需切换回 kinematic 模型。
- **未考虑加减速**：轮胎的摩擦力由纵向力和侧向力共同分配。弯道中踩刹车会降低可用的侧向力极限。
- **参数难以获取**：侧偏刚度和摩擦系数会随轮胎型号、温度和路面状况变化。实际应用中通常通过行驶数据进行估计。

## 8. 思考题

1. 后备箱装满重物导致质心后移。 $K$ 会如何变化？如果 $K$ 变为负数会发生什么？

<details><summary>答案</summary>

$l_r$ 减小而 $l_f$ 增大，因此式 (5) 中的 $K$ 会变小。当 $K < 0$ 时表现为过度转向（oversteer）。在 $v_x = \sqrt{-L/K}$ 处，式 (6) 的分母为零，旋转角速度趋于发散；超过该速度后，甚至连直线行驶也会变得不稳定。

</details>

2. 在干燥路面（ $\mu$ = 0.9）上，通过半径为 50 m 的弯道时最高车速是多少？在结冰路面（ $\mu$ = 0.1）上呢？

<details><summary>答案</summary>

由于 $v^2/R \leq \mu g$，干燥路面上的最高速度为 $\sqrt{0.9 \times 9.81 \times 50} \approx 21$ m/s，结冰路面上为 $\sqrt{0.1 \times 9.81 \times 50} \approx 7$ m/s。仅使用 kinematic 模型的规划器无法感知这一差异，因此必须额外加入横向加速度限制。

</details>

## 参考资料

**论文**

1. P. Riekert, T. E. Schunck, [Zur Fahrmechanik des gummibereiften Kraftfahrzeugs](https://doi.org/10.1007/BF02086921), Ingenieur-Archiv, 1940<br>横向动力学自行车模型的原始文献（德语）。
2. E. Bakker, L. Nyborg, H. B. Pacejka, [Tyre Modelling for Use in Vehicle Dynamics Studies](https://doi.org/10.4271/870421), SAE Technical Paper 870421, 1987<br>Magic formula 的早期原始论文，阐述了各系数的物理意义。
3. H. B. Pacejka, [Tire and Vehicle Dynamics, 3rd ed.](https://doi.org/10.1016/C2010-0-68548-8), Butterworth-Heinemann, 2012<br>将不足转向与轮胎饱和纳入统一体系的标准教材。

**延伸阅读**

- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012
- J. Kong et al., *Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE Intelligent Vehicles Symposium, 2015
