<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PID

> **一句话总结**：将偏离路径的横向距离、其积分以及其变化率分别乘以增益后相加，输出转向角。
>
> **全称**：PID = Proportional-Integral-Derivative，比例-积分-微分
>
> **缩写**：LQR（Linear Quadratic Regulator，线性二次调节器） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **先修阅读**：[Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/01_pid/run.py`
>
> **在线试玩**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/pid/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/01_pid/README.md)

![PID 横向控制](../../assets/figures/pid_lateral.svg)

## 1. 直观理解

如果车辆向左偏离车道，就向右打方向盘。PID 将这一动作拆分为三个部分：

- **P（现在）**：偏离得越多，转向幅度越大。
- **D（未来）**：如果车辆已经在往回修正，就提前回正方向盘。
- **I（过去）**：如果误差持续存在，就逐步再多打一点方向盘。

本主题的核心问题只有一个：**为什么只用 P 不行？**

![动态示例](results/animation.gif)

上图展示了没有微分项时，车辆会不断加剧振荡并最终冲出路径。增大微分增益后，振荡会迅速收敛。

## 2. 问题定义

- **输入**：横向误差 $e$、航向角误差 $\theta_e$
- **输出**：前轮转向角 $\delta$
- **假设**：轮胎无侧滑（[kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md)）

| 符号 | 含义 |
| --- | --- |
| $e, \theta_e$ | 横向误差、航向角误差 |
| $k_p, k_i, k_d$ | 比例、积分、微分增益 |
| $L, v$ | 轴距、车速 |
| $\tau$ | 转向执行器时间常数 |
| $R$ | 道路曲率半径 |

## 3. 公式推导

**第 1 步：将三项相加。** 向左偏离（ $e > 0$）时需要向右转向（ $\delta < 0$），因此前面加上负号。

$$
\delta = -\left(k_p e + k_i \int e dt + k_d \dot{e}\right) \qquad (1)
$$

**第 2 步：不直接计算数值微分。** 对测量值直接求数值微分会放大噪声。横向误差的变化率可以直接由几何关系得出。

$$
\dot{e} = v \sin\theta_e \qquad (2)
$$

## 4. 分析与预测

在直道上且误差较小时，有 $\ddot{e} = v\dot{\theta}_e = (v^2/L)\delta$。令 $k_i = 0$ 并将式 (1) 代入，可得

$$
\ddot{e} + \frac{v^2}{L}k_d \dot{e} + \frac{v^2}{L}k_p e = 0 \qquad (3)
$$

当 $k_d = 0$ 时，阻尼项消失。车辆会像弹簧上的振子一样永不停止地来回振荡。**这就是仅靠 P 控制无法跟踪路径的原因。**

如果把转向滞后 $\tau$ 考虑进来，特征方程会变成三次方程：

$$
\tau s^3 + s^2 + \frac{v^2}{L}k_d s + \frac{v^2}{L}k_p = 0
$$

应用 Routh 稳定性判据，即可得到稳定条件：

$$
k_d > \tau k_p \qquad (4)
$$

在弯道上则会出现另一个问题。要沿着半径为 $R$ 的圆弧行驶，车辆必须始终保持 $\arctan(L/R)$ 的转向角。当 $k_i = 0$ 时，这个转向角只能由非零误差产生，因此会留下稳态误差：

$$
e_{ss} = -\frac{\arctan(L/R)}{k_p} \qquad (5)
$$

> **预测**
> 1. 当 $k_d = 0$ 时，无论 $k_p$ 取何值，系统都不稳定。
> 2. 所需的最小 $k_d$ 与 $k_p$ 成正比，并且由于控制周期的存在，会大于式 (4) 给出的值。
> 3. 在弯道上车辆会按式 (5) 的大小向外侧偏移，加入 I 项后该偏移会消失。

包含控制周期时的稳定边界，通过数值求解离散时间模型特征值模长恰好为 1 的位置得到。

## 5. 代码实现

核心逻辑是 [pid.py](pid.py) 中的四行代码。

```python
lateral_error, heading_error = path.errors(state)
self.integral += lateral_error * CONTROL_DT
error_rate = state.v * np.sin(heading_error)                                                   # 式 (2)
return 0.0, -(self.kp * lateral_error + self.ki * self.integral + self.kd * error_rate)        # 式 (1)
```

## 6. 实验

**实验条件**：轴距 2.7 m， $\tau$ = 0.2 s，控制周期 0.05 s，v = 10 m/s。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 稳定边界

![稳定边界](results/stability.png)

左图是从偏离路径 0.5 m 的初始状态出发的结果。在 $k_d$ = 0 时，振荡持续发散。

| $k_p$ | 预测：仅转向滞后 | 预测：含控制周期 | 实测值 |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.020 | 0.023 | 0.025 |
| 0.2 | 0.040 | 0.047 | 0.049 |
| 0.4 | 0.080 | 0.098 | 0.100 |
| 0.6 | 0.120 | 0.155 | 0.156 |

预测 1 和预测 2 均得到验证。实测稳定边界始终大于 0，并且与包含控制周期的预测值相差不超过 0.003。

### 6.2 弯道上的稳态误差

![稳态误差](results/steady_error.png)

在半径 50 m 的圆弧上行驶的结果。负值表示向弯道外侧偏移。

| $k_p$ | $k_i$ | 预测值 [m] | 实测值 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0 | -0.539 | -0.534 |
| 0.2 | 0 | -0.270 | -0.268 |
| 0.4 | 0 | -0.135 | -0.134 |
| 0.2 | 0.05 | 0 | -0.008 |

预测 3 的误差在约 1% 以内。加入 I 项后剩余的 0.008 m 只是尚未完全收敛的值。

**总结**：D 项不是可选项而是必需项，且 $k_d$ 的取值应明显大于边界 $0.25k_p$。

## 7. 局限性

- **不知道道路曲率**：只能在误差产生之后被动响应。提前利用曲率的前馈控制在 [LQR](../04_lqr/README.zh.md) 中介绍。
- **增益物理意义不够直观**：利用路径几何关系的 [Pure Pursuit](../02_pure_pursuit/README.zh.md) 只有一个参数。
- **对大误差适应性差**：增益过大会触及转向极限，导致跟踪失败。具体结果见 [综合对比](../06_comparison/README.zh.md)。

## 8. 思考题

1. 当 $k_p$ = 0.5、 $\tau$ = 0.3 s 且忽略控制周期时， $k_d$ 至少应为多少？

<details><summary>答案</summary>

由式 (4) 可得 $k_d > 0.3 \times 0.5 = 0.15$。若存在控制周期延迟，则需要更大的值。

</details>

2. 式 (4) 中没有出现车速。那么车速变化时是否也可以使用同一组增益？

<details><summary>答案</summary>

如果只看稳定性且延迟只有 $\tau$，确实如此。但由于式 (3) 中的系数与 $v^2$ 成正比，车速变化会改变响应速度与阻尼比。此外，车速越高响应越快，控制周期延迟的影响也会随之放大，因此实际应用中需要根据车速动态调整增益。

</details>

## 参考资料

**论文**

1. N. Minorsky, [Directional Stability of Automatically Steered Bodies](https://doi.org/10.1111/j.1559-3584.1922.tb04958.x), Journal of the American Society for Naval Engineers, 1922<br>起源于船舶自动操舵的 PID 控制奠基性论文。
2. R. Marino, S. Scalzi, M. Netto, [Nested PID Steering Control for Lane Keeping in Autonomous Vehicles](https://doi.org/10.1016/j.conengprac.2011.08.005), Control Engineering Practice, 2011<br>在车道保持中采用嵌套 PID 控制的示例。
3. K. H. Ang, G. Chong, Y. Li, [PID Control System Analysis, Design, and Technology](https://doi.org/10.1109/TCST.2005.847331), IEEE Transactions on Control Systems Technology, 2005 ([免费公开版](https://eprints.gla.ac.uk/3817/))<br>系统整理了各项作用、参数整定以及积分饱和（integral windup）问题。

**延伸阅读**

- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press
- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving) 中的控制章节
