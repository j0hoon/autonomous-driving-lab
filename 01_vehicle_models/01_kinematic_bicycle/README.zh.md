<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kinematic Bicycle Model

> **一句话总结**：假设车轮不发生侧滑，仅根据车速与转向角计算车辆的运动。
>
> **缩写说明**：RK4（4 阶 Runge-Kutta 法，以两位提出者命名的数值积分方法） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：无 · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 01_vehicle_models/01_kinematic_bicycle/run.py`
>
> **在线交互**：[在浏览器中调参体验的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/kinematic_bicycle/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/01_vehicle_models/01_kinematic_bicycle/README.md)

![Kinematic bicycle model](../../assets/figures/kinematic_bicycle.svg)

## 1. 直观理解

想象一下慢速骑自行车的情景：车把轻微转动时转弯半径很大，大幅转动时转弯半径很小。我们并不需要知道车重或轮胎特性，因为车轮只会沿着自身朝向的方向滚动。

将汽车左右两侧的车轮合并为单轮后，其运动规律与自行车相同。本仓库中的所有控制实验都基于这一模型运行。因此我们必须首先确认一个问题：**仿真中的误差究竟来自控制器，还是来自数值积分方法？**

![动态示例](results/animation.gif)

相同的模型、相同的时间步长：欧拉法会逐渐偏离圆周向外偏移，而中点法则始终保持在圆周上。

## 2. 问题定义

- **输入**：加速度 $a$、转向指令 $u$
- **输出**：位置 $(x, y)$、航向角 $\theta$、速度 $v$ 以及实际转向角 $\delta$ 的变化
- **假设**：车轮不发生侧滑、路面平坦、可将左右车轮合并为单轨模型

| 符号 | 含义 |
| --- | --- |
| $(x, y)$ | 后轴中心位置 |
| $L$ | 轴距（2.7 m） |
| $R$ | 转弯半径 |
| $\omega$ | 车辆横摆角速度 $\dot{\theta}$ |
| $\tau$ | 转向执行器时间常数（0.2 s） |
| $\dot{\delta}_{max}$ | 转向角速度上限（60 deg/s） |
| $\Delta t$ | 积分时间步长 |

## 3. 公式推导

**第 1 步：后轮仅沿车身朝向运动。** 由于不存在侧滑，速度方向即为 $\theta$。

$$
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta \qquad (1)
$$

**第 2 步：确定瞬时旋转中心。** 每个车轮都绕着与其滚动方向垂直的直线上的某一点旋转。前后轮垂线的交点即为旋转中心，两个车轮与旋转中心构成一个直角三角形。

$$
\tan\delta = \frac{L}{R} \qquad (2)
$$

**第 3 步：求横摆角速度。** 以速度 $v$ 沿半径为 $R$ 的圆周运动时，角速度为 $v/R$。

$$
\dot{\theta} = \frac{v}{R} = \frac{v}{L}\tan\delta, \qquad \dot{v} = a \qquad (3)
$$

**第 4 步：引入转向延迟。** 实际转向机构无法瞬时响应指令，且转动速度存在上限。

$$
\dot{\delta} = \text{clip}\left(\frac{u - \delta}{\tau}, -\dot{\delta}_{max}, \dot{\delta}_{max}\right) \qquad (4)
$$

## 4. 分析与预测

计算机以离散时间步长 $\Delta t$ 对式 (1) 和式 (3) 进行积分。我们可以提前推导出车辆绕半径为 $R$ 的圆行驶时产生的误差。

**欧拉法**在时间步 $\Delta t$ 内始终沿着区间**起点**的航向直线前进。由于真实平均航向位于起点与终点的中间，每一步都会产生 $\omega\Delta t/2$ 的航向偏差。最终整个圆轨迹会以起点为中心偏转该角度。圆上距离起点最远的点到起点的距离为 $2R$，因此

$$
E_{Euler} = 2R \cdot \frac{\omega\Delta t}{2} = v\Delta t \qquad (5)
$$

**中点法**采用区间中点处的航向。方向是准确的，但由于以直线走完圆弧的长度，步长会比弦长略长，比例为 $1 + (\omega\Delta t)^2/24$。

$$
E_{mid} = 2R \cdot \frac{(\omega\Delta t)^2}{24} \qquad (6)
$$

**转向延迟**在式 (4) 中当实际角度与指令之差超过 $\tau\dot{\delta}_{max}$ 时会触发角速度上限。在当前参数下，该阈值为 0.2 s × 60 deg/s = 12 deg。

> **预测**
> 1. 欧拉法的误差与 $\Delta t$ 成正比，中点法的误差与 $\Delta t^2$ 成正比，具体数值分别由式 (5)、(6) 给出。
> 2. 对于不超过 12 deg 的转向指令，无论幅值大小，均在 0.2 s 时达到目标值的 63%；更大的指令则需要更长时间。

## 5. 代码实现

积分方法实现于 [integrators.py](integrators.py)。欧拉法与中点法仅相差一行代码。

```python
# 欧拉法
return pose + dt * derivative(pose, v, steer, wheelbase)

# 中点法：先前进半步查看航向，再从起点重新前进一整步
half = pose + 0.5 * dt * derivative(pose, v, steer, wheelbase)
return pose + dt * derivative(half, v, steer, wheelbase)
```

控制章节所用的公共车辆模型位于 [adlab/vehicle.py](../../adlab/vehicle.py)。其中包含式 (4)，并对位置与航向采用与中点法相同的方式进行积分。

## 6. 实验

完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 积分方法引入的误差

![积分误差](results/integration.png)

**实验条件**：R = 25 m，v = 10 m/s，行驶整整一圈过程中的最大位置误差

| $\Delta t$ [s] | 欧拉法 预测 / 实测 [m] | 中点法 预测 / 实测 [m] | RK4 实测 [m] |
| ---: | ---: | ---: | ---: |
| 0.005 | 0.050 / 0.050 | 8.3e-06 / 8.3e-06 | 1.5e-11 |
| 0.05 | 0.500 / 0.500 | 8.3e-04 / 8.3e-04 | 2.8e-09 |
| 0.5 | 5.000 / 5.001 | 8.3e-02 / 8.3e-02 | 2.8e-05 |

预测 1 成立。从左图可以看出，欧拉法的轨迹并不是半径变大了，而是整体发生了**旋转**。

这一差异在实际开发中确实引发过问题。控制章节的实验最初使用欧拉法运行，结果在弯道上测得的稳态误差总是与理论预测存在细微偏差。问题并不在控制器，而是积分引入的偏差。改用中点法后，我们重新测量了所有实验结果。

虽然 RK4 的精度高得多，但公共模型并未采用它。在 0.005 s 的步长下，中点法的误差已降至 0.01 mm 量级，与控制误差相比完全可以忽略。

### 6.2 转向执行器

![转向响应](results/steering.png)

施加阶跃转向指令后，测量实际转向角达到指令值 63% 所需的时间。

| 转向指令 [deg] | 预测 [s] | 实测 [s] |
| ---: | ---: | ---: |
| 5 | 0.200 | 0.200 |
| 12 | 0.200 | 0.200 |
| 30 | 0.317 | 0.317 |

预测 2 成立。指令幅值增大时，执行器的响应会变慢。在控制章节中，较大的初始误差之所以会导致控制器失稳，正是源于此。

**小结**：当理论预测与实验结果不一致时，在怀疑控制器之前应先检查仿真器。只要跑一个已知真值的圆就足以验证。

## 7. 局限性

- **高速下会失效**：车速提高后轮胎会发生侧滑，式 (2) 的几何关系不再成立。从何时开始失效、误差有多大，将在 [Dynamic Bicycle Model](../02_dynamic_bicycle/README.zh.md) 中进一步验证。
- **忽略摩擦约束**：在该模型中，无论车速多快、弯道多急，车辆都不会发生打滑。
- **未区分左右轮**：实车转弯时内侧前轮的转角大于外侧前轮。在狭窄停车场等场景中必须考虑这一差异。

## 8. 思考题

1. 该车辆的最大转向角限制为 35 deg，其最小转弯半径是多少？

<details><summary>答案</summary>

由式 (2) 可得 $R = L/\tan\delta = 2.7/\tan 35^\circ \approx 3.9$ m。这是后轴中心处的转弯半径，车身外侧角点划出的圆半径会更大。

</details>

2. 使用欧拉法在直线道路上行驶时，积分误差是多少？

<details><summary>答案</summary>

为 0。当 $\omega = 0$ 时，区间起点与中点的航向角完全相同。因此，仅在直线道路上测试无法发现积分方法的问题。

</details>

## 参考资料

**论文**

1. R. Rajamani, [Vehicle Dynamics and Control, 2nd ed.](https://doi.org/10.1007/978-1-4614-1433-9), Springer, 2012<br>模型的标准推导以及无侧滑假设。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>两种模型的预测误差对比以及离散化步长的影响。
3. P. Polack, F. Altché, B. d'Andréa-Novel, A. de La Fortelle, [The Kinematic Bicycle Model: A Consistent Model for Planning Feasible Trajectories for Autonomous Vehicles?](https://doi.org/10.1109/IVS.2017.7995816), IEEE Intelligent Vehicles Symposium, 2017 ([公开预印本](https://polytechnique.hal.science/hal-01520869))<br>该模型在横向加速度多大范围内仍然可信。

**拓展阅读**

- [chhRobotics](https://github.com/CHH3213/chhRobotics) 中的车辆模型整理
