<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Frenet Lattice Planner

> **一句话总结**：以道路为基准生成大量平滑的候选轨迹，并从中选出安全且代价最低的一条。
>
> **名称解析**：Frenet = 提出沿曲线运动坐标系的数学家 Jean Frédéric Frenet 的名字 · Lattice = 格栅、晶格，指规则排列的候选轨迹集合
>
> **缩写**：CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Frenet 坐标系](../../00_foundations/01_frenet/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/04_frenet_lattice/run.py`
>
> **动手体验**：[可在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/frenet_lattice/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/04_frenet_lattice/README.md)

![Frenet lattice](../../assets/figures/frenet_lattice.svg)

## 1. 直观理解

在道路上行驶时，没有必要搜索整张地图。大部分任务只是“沿着车道行驶，必要时稍微向左或向右避让”。在沿道路展开的 Frenet 坐标系中，这就简化为决定横向偏移 $d$ 应该调整到多少的问题。

因此，我们预先选定几组目标横向位置 $d$ 和持续时间，用平滑曲线将当前状态分别连接到各个目标，丢弃发生碰撞或超出极限的轨迹，然后选出最优的一条。这个过程每 0.2 秒重复一次。

核心问题是：**生成的候选轨迹越多，行驶表现就一定越好吗？**

![动态示例](results/animation.gif)

每 0.2 秒重新生成 81 条候选轨迹。红色为被剔除的候选轨迹，绿色为可行候选轨迹，橙色为最终选中的轨迹。

## 2. 问题定义

- **输入**：参考路径、当前状态 $(s, \dot{s}, \ddot{s}, d, \dot{d}, \ddot{d})$、障碍物
- **输出**：随时间变化的轨迹 $s(t), d(t)$
- **假设**：障碍物静止不动，且车辆能够精确跟踪规划出的轨迹

| 符号 | 含义 |
| --- | --- |
| $T$ | 轨迹时长（时间） |
| $d_f$ | 末端横向位置 |
| $v_f$ | 末端速度 |
| $D$ | 变道宽度 |
| $\tau$ | 归一化时间 $t/T$ |
| $\kappa$ | 道路曲率 |

## 3. 公式推导

**第 1 步：横向轨迹是五次多项式。** 让我们最小化会损害乘坐舒适性的加加速度（jerk）平方积分。

$$
\min \int_0^T \dddot{d}(t)^2 dt \qquad (1)
$$

根据变分法，最优解的六阶导数必须为 0。也就是说它是一个五次多项式，其 6 个系数由起止两端的位置、速度和加速度唯一确定。

**第 2 步：求解系数。** 减去起始状态的贡献后，剩余差值记为 $h$、 $\Delta v$、 $\Delta a$，则 $t^3, t^4, t^5$ 的系数为

$$
h = d_f - d_0 - \dot{d}_0 T - \frac{1}{2}\ddot{d}_0 T^2, \qquad \Delta v = \dot{d}_f - \dot{d}_0 - \ddot{d}_0 T, \qquad \Delta a = \ddot{d}_f - \ddot{d}_0 \qquad (2)
$$

$$
c_3 = \frac{20h - 8\Delta v T + \Delta a T^2}{2T^3}, \qquad c_4 = \frac{-15h + 7\Delta v T - \Delta a T^2}{T^4}, \qquad c_5 = \frac{12h - 6\Delta v T + \Delta a T^2}{2T^5} \qquad (3)
$$

**第 3 步：纵向轨迹是四次多项式。** 如果只匹配末端速度而不规定要行驶多远，就少了一个边界条件，从而降为四次多项式。

**第 4 步：按代价筛选。**

$$
J = w_j \int_0^T (\dddot{d}^2 + \dddot{s}^2) dt + w_t T + w_d d_f^2 + w_v (v_f - v_{ref})^2 \qquad (4)
$$

**第 5 步：剔除不可行轨迹。** 将候选轨迹转换到笛卡尔坐标系下，检查曲率、横向加速度以及与障碍物之间的安全余量。

## 4. 分析与预测

从横向静止状态出发、横向移动宽度 $D$ 的变道轨迹为 $d(t) = D(10\tau^3 - 15\tau^4 + 6\tau^5)$。求两次导数找最大值，求三次导数并积分，可得

$$
\max|\ddot{d}| = \frac{10}{\sqrt{3}}\frac{D}{T^2} \approx 5.77\frac{D}{T^2}, \qquad \int_0^T \dddot{d}^2 dt = \frac{720D^2}{T^5} \qquad (5)
$$

在弯道上，还需要叠加沿道路行驶所需的向心加速度 $v^2\kappa$。

$$
a_{max} \approx v^2\kappa + \frac{10}{\sqrt{3}}\frac{D}{T^2} \qquad (6)
$$

> **预测**
> 1. 变道时间延长一倍，横向加速度降为原来的 1/4，jerk 代价降为原来的 1/32。
> 2. 在弯道上完成同样的变道，横向加速度会额外增加 $v^2\kappa$，难度更大。
> 3. 增加候选轨迹数量时，计算时间会成比例增加，而行驶会变得越来越平顺。

## 5. 实现

[lattice.py](lattice.py) 将所有候选轨迹打包到一个数组中进行向量化批量计算。

```python
s = quartic(s_state, self.speed, self.duration)
d = quintic(d_state, (self.offset, 0.0, 0.0), self.duration)                          # 式 (2), (3)
x, y, yaw, curvature, speed = to_cartesian(self.road, t, evaluate(s, t), evaluate(d, t))
feasible = np.abs(curvature).max(axis=1) < MAX_CURVATURE
feasible &= np.abs(speed**2 * curvature).max(axis=1) < MAX_LATERAL_ACCEL
feasible &= self.road.car_clearance(x, y, yaw).min(axis=1) > self.margin
```

`drive` 每 0.2 秒重新规划一次。如果没有新的可行解，**就继续沿用上一条轨迹。** 这一行代码为何必不可少，将在 6.2 节中验证。

## 6. 实验

**条件**：v = 10 m/s。避障实验在 S 形道路上放置了 3 个障碍物，并将 3 种末端时间（3、4、5 秒）与 3 种目标速度进行组合。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 变道时间

![变道实验](results/lane_change.png)

变道宽度为 3.5 m，弯道为半径 50 m 的左转弯。表中数值为最大横向加速度 [m/s²]。

| $T$ [s] | 直道：预测 | 直道：实测 | 弯道：预测 | 弯道：实测 | jerk² 积分：预测 | 实测 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 5.05 | 4.96 | 7.05 | 7.00 | 275.62 | 275.64 |
| 3 | 2.25 | 2.21 | 4.25 | 4.23 | 36.30 | 36.30 |
| 4 | 1.26 | 1.25 | 3.26 | 3.25 | 8.61 | 8.61 |
| 6 | 0.56 | 0.56 | 2.56 | 2.55 | 1.13 | 1.13 |

预测 1 和预测 2 的误差在 2% 以内。若将舒适性标准定为 2.5 m/s²，直道上 3 秒即可满足，但在这个弯道上即使 6 秒也不够。

### 6.2 候选轨迹越多越好吗

![避障实验](results/avoidance.png)

上图中绿色表示通过筛选的候选轨迹，粉色表示被剔除的候选轨迹。

| 横向候选数 | 总候选数 | 规划耗时 [ms] | 不复用上一条轨迹时 | jerk² 积分 | 最小余量 [m] |
| ---: | ---: | ---: | --- | ---: | ---: |
| 3 | 27 | 1.0 | 完赛 | 20.2 | 0.33 |
| 5 | 45 | 1.4 | 完赛 | 16.4 | 0.30 |
| 9 | 81 | 2.1 | **失败** | 28.7 | 0.29 |
| 17 | 153 | 3.5 | **失败** | 11.9 | 0.29 |
| 33 | 297 | 6.3 | **失败** | 13.0 | 0.29 |
| 65 | 585 | 12.4 | 完赛 | 23.7 | 0.28 |

**预测 3 只对了一半。** 计算时间几乎与候选数量成正比，但行驶平顺性并没有稳定变好。更令人意外的是，增加候选数量后反而出现了**因无解而停车的情况**。

排查失败瞬间发现，上一条轨迹的障碍物余量为 0.292 m，比 0.3 m 的允许阈值少了 8 mm。

1. 候选轨迹越密集，代价最低的轨迹往往越贴近约束边界。
2. 碰撞仅在间隔约 0.1 秒的离散采样点上检测。0.2 秒后重新规划时，采样点位置发生变化，刚才还通过检测的轨迹这一次就可能被判为越界。
3. 此时车辆已经行至障碍物旁，没有足够时间向外大幅度避让，导致所有候选轨迹全被淘汰。

允许继续沿用上一条轨迹后，所有实验均顺利跑完全程。行驶未能持续变平顺的原因也类似：式 (4) 衡量的是**单次**规划的代价，而不是不断切换规划后整段行驶过程的代价。

**总结**：lattice 的质量与其说取决于候选轨迹的数量，不如说取决于如何让前后连续的规划彼此不发生矛盾。

## 7. 局限性

- **只能生成预设形状的轨迹**：每次只朝一个方向单调避让，无法在单条轨迹内生成 S 形连续绕行路径。[基于优化的轨迹规划](../05_path_optimization/README.zh.md) 没有这一限制。
- **不适用于低速场景**：若将 $d$ 设为时间的函数，在车辆几乎静止时也可能出现横向原地平移的轨迹。低速下通常改用 $d(s)$。
- **需要较大的安全余量**：若只把余量当作硬约束，轨迹会紧贴边界擦边通过。通常也会把到障碍物的距离加入代价函数中。

## 8. 自测题

1. 在直道上进行宽度为 3.5 m 的变道时，若要将横向加速度保持在 1 m/s² 以下，至少需要多少秒？

<details><summary>答案</summary>

由式 (5) 可得 $T \ge \sqrt{5.77 \times 3.5 / 1} \approx 4.5$ 秒。

</details>

2. 如果重新规划时只把位置作为初始状态，而将横向速度和横向加速度设为 0，会发生什么？

<details><summary>答案</summary>

每次更新规划时，横向速度和横向加速度都会发生跳变。相当于正在横向移动的车辆在每个周期都要从零重新起步，导致变道变慢并引发方向盘抖动。

</details>

## 参考资料

**论文**

1. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>提出基于代价函数筛选纵向与横向多项式候选轨迹的开山之作。
2. M. Werling, S. Kammel, J. Ziegler, L. Gröll, [Optimal Trajectories for Time-Critical Street Scenarios Using Discretized Terminal Manifolds](https://doi.org/10.1177/0278364911423042), International Journal of Robotics Research, 2012<br>探讨了末端状态离散化数量对规划结果的影响。
3. M. McNaughton, C. Urmson, J. M. Dolan, J.-W. Lee, [Motion Planning for Autonomous Driving with a Conformal Spatiotemporal Lattice](https://doi.org/10.1109/ICRA.2011.5980223), ICRA, 2011 ([免费公开版](https://www.ri.cmu.edu/publications/motion-planning-for-autonomous-driving-with-a-conformal-spatiotemporal-lattice/))<br>另一类在贴合道路几何形状的时空网格上进行搜索的 lattice 规划方法。

**延伸阅读**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的 Frenet Optimal Trajectory 示例
