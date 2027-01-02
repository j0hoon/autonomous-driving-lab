<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Stanley

> **一句话总结**：使前轮与路径保持平行，并根据前轮偏离路径的程度向路径方向多打转向角。
>
> **名称由来**：Stanley = 在 2005 年无人驾驶沙漠挑战赛（DARPA Grand Challenge）中夺冠的斯坦福大学车辆名称
>
> **缩写**：DARPA（Defense Advanced Research Projects Agency，美国国防高级研究计划局） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Pure Pursuit](../02_pure_pursuit/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/03_stanley/run.py`
>
> **亲自体验**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/stanley/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/03_stanley/README.md)

![Stanley 几何示意图](../../assets/figures/stanley_geometry.svg)

## 1. 直观理解

Pure Pursuit 看向前方的一个目标点，而 Stanley 看向**前轮正下方的路径**。它做两件事：

- 将前轮转向与路径相同的方向。
- 如果前轮偏离了路径，就向路径一侧多打一点方向；车速越快，多打的幅度越小。

这正是 2005 年 DARPA Grand Challenge 冠军车辆 Stanley 所采用的方法。

这个主题的核心问题只有一个：**为什么要除以速度？**

![动态示例](results/animation.gif)

即使速度相差 3 倍，误差衰减所需的时间也大致相同。

## 2. 问题定义

- **输入**：前轴横向误差 $e_f$、航向角误差 $\theta_e$、车速 $v$
- **输出**：前轮转向角 $\delta$
- **假设**：轮胎不发生侧滑（[运动学自行车模型](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md)）

| 符号 | 含义 |
| --- | --- |
| $e_f$ | 前轴中心的横向误差 |
| $e$ | 后轴中心的横向误差 |
| $\theta_e$ | 航向角误差（车辆航向角减去路径方向角） |
| $k$ | 增益 [1/s] |
| $L, v$ | 轴距、速度 |
| $\tau$ | 转向执行器时间常数 |

## 3. 公式推导

**第 1 步：求出前轮的运动方向。** 前轮的行进方向相对于路径倾斜了 $\theta_e + \delta$。当转向角较小时，前轮速度大小等于 $v$，因此

$$
\dot{e}_f = v \sin(\theta_e + \delta) \qquad (1)
$$

**第 2 步：使误差呈指数衰减。** 要让 $\dot{e}_f = -k e_f$，在小角度下必须满足 $\theta_e + \delta = -k e_f / v$。为保证即使误差很大时修正量也不会超过 90 度，加上 $\arctan$：

$$
\delta = -\theta_e - \arctan\left(\frac{k e_f}{v}\right) \qquad (2)
$$

这就是除以速度的原因：车速越快，相同角度下靠近路径的速度就越快，因此只有除以 $v$，趋近路径的速率才会保持恒定。

## 4. 分析与预测

将式 (2) 代入式 (1)，可得

$$
\dot{e}_f = -\frac{k e_f}{\sqrt{1 + (k e_f / v)^2}} \approx -k e_f \qquad (3)
$$

当误差较小时，无论车速多少， $e_f$ 都会以时间常数 $1/k$ 衰减。

考虑转向延迟 $\tau$ 进行线性化后，特征方程如下：

$$
\tau s^3 + s^2 + \left(\frac{v}{L} + k\right)s + \frac{kv}{L} = 0
$$

应用劳斯（Routh）判据可知，当 $v \le L/\tau$ 时系统始终稳定；当车速更快时，增益存在上限：

$$
k < \frac{v}{\tau v - L} \qquad (4)
$$

在弯道中，即使前轮正好踩在路径上，后轮也会向内侧偏离。当前轮沿半径为 $R$ 的圆行驶时，后轮沿半径为 $\sqrt{R^2 - L^2}$ 的圆行驶：

$$
e = R - \sqrt{R^2 - L^2} \approx \frac{L^2}{2R} \qquad (5)
$$

> **预测**
> 1. 收敛时间与速度无关，恒为 $1/k$。
> 2. 速度越快，可用的最大增益越小。
> 3. 在弯道上，后轮会向内侧偏离式 (5) 给出的距离。

## 5. 实现

核心在于 [stanley.py](stanley.py) 中的两部分：先将以后轴为基准的状态转换到前轴，再应用式 (2)。

```python
front = replace(state, x=state.x + self.wheelbase * np.cos(state.yaw),
                y=state.y + self.wheelbase * np.sin(state.yaw))
front_error, heading_error = path.errors(front)
return 0.0, float(-heading_error - np.arctan2(self.gain * front_error, state.v))   # 式 (2)
```

使用 `arctan2` 可以确保在静止状态（ $v = 0$）下也不会发生除以零的错误。

## 6. 实验

**条件**：轴距 2.7 m， $\tau$ = 0.2 s，控制周期 0.05 s。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 收敛时间与稳定边界

![收敛与稳定边界](results/stability.png)

左图是在 $k$ = 0.5 /s、初始误差 0.5 m 条件下测得的结果，记录了误差减小到初始值 $1/e$ 所需的时间。

| v [m/s] | 预测时间常数 [s] | 实测 [s] |
| ---: | ---: | ---: |
| 5 | 2.00 | 1.90 |
| 10 | 2.00 | 2.00 |
| 15 | 2.00 | 1.95 |

预测 1 成立，三种速度下的曲线几乎重合。

| v [m/s] | 预测：仅转向延迟 [1/s] | 预测：含控制周期 [1/s] | 实测 [1/s] |
| ---: | ---: | ---: | ---: |
| 5 | 始终稳定 | 24.41 | 23.95 |
| 10 | 始终稳定 | 12.09 | 12.61 |
| 15 | 50.0 | 7.25 | 7.48 |
| 20 | 15.4 | 5.45 | 5.61 |
| 25 | 10.9 | 4.54 | 4.66 |

预测 2 也成立。但仅考虑转向延迟的式 (4) 会大幅高估实际稳定上限。式 (4) 认为在 10 m/s 下始终稳定，而实际上在 $k$ = 12.6 时就会失稳。**如果忽略控制周期，结论本身就是错的。**

### 6.2 弯道上的后轮误差

![弯道跟踪](results/curve.png)

| R [m] | 预测 [m] | 实测 [m] |
| ---: | ---: | ---: |
| 25 | 0.146 | 0.144 |
| 50 | 0.073 | 0.069 |
| 100 | 0.036 | 0.033 |

预测 3 与实测结果误差在 4 mm 以内。即使调整增益，这个误差也不会消失，因为它是以前轮为控制基准所必然带来的结果。

**总结**：远小于稳定极限的 $k$ = 1~2 /s 是一个很好的初始选择。

## 7. 局限性

- **以后轴为基准时会向内侧偏移**：弯道越急，式 (5) 的误差越大。
- **没有前瞻（lookahead）**：由于只使用路径当前位置的切线方向，曲率变化时响应会滞后一个转向延迟时间。
- **对路径方向敏感**：由于 $\theta_e$ 直接叠加到转向角上，路径若不够平滑，方向盘就会抖动。
- **高速下精度下降**：未考虑轮胎侧滑的影响。

## 8. 思考题

1. 一辆轴距为 3 m 的车辆沿着半径为 20 m 的圆行驶，后轮会向内侧偏离多少？

<details><summary>答案</summary>

由式 (5) 得 $L^2/(2R) = 9/40 = 0.225$ m，精确值为 0.226 m。

</details>

2. 当误差非常大（ $k e_f \gg v$）时，车辆会如何运动？

<details><summary>答案</summary>

$\arctan$ 项趋近于 90 度，式 (3) 变为 $\dot{e}_f \approx -v$。前轮会垂直朝路径驶去，误差不再呈指数衰减，而是以恒定速率线性减小。在实际车辆中，受转向角极限限制，实际收敛速度会更慢。

</details>

## 参考资料

**论文**

1. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun, [Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing](https://doi.org/10.1109/ACC.2007.4282788), American Control Conference, 2007 ([免费公开版](https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf))<br>控制律的推导与收敛性分析。
2. S. Thrun et al., [Stanley: The Robot that Won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), Journal of Field Robotics, 2006 ([免费公开版](https://ai.stanford.edu/~gabeh/papers/thrun.stanley05.pdf))<br>控制器在整车系统中的实际应用架构。
3. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>在不同增益、车速和路径形状下与其他路径跟踪控制器的横向对比。

**延伸阅读**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的 Stanley 示例
