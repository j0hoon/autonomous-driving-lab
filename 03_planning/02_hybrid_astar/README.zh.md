<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Hybrid A\*

> **一句话总结**：将车辆运动学引入 A\* 搜索，从一开始就只寻找车辆能够实际跟随的路径。
>
> **名称解析**：Hybrid A\* = 混合了栅格搜索（A\*）与连续车辆运动
>
> **缩略语**：RMS（Root Mean Square，均方根） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[A\*](../01_astar/README.zh.md)、[Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/02_hybrid_astar/run.py`（约 20 秒）
>
> **在线体验**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/hybrid_astar/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/02_hybrid_astar/README.md)

![A\* 与 Hybrid A\*](../../assets/figures/hybrid_astar.svg)

## 1. 直观理解

A\* 规划的路径连接的是栅格单元的中心。汽车无法原地转向，因此不可能沿着 $90^\circ$ 折角的路径行驶。

Hybrid A\* 不按栅格步进，而是沿着**车辆的实际运动**向前推进。将方向盘打向左侧、居中或右侧行驶一小段距离后，直接保存到达的连续位姿。栅格仅用于判断“相似的位姿是否已经访问过”。

但状态空间加入了航向角，搜索量会急剧增大。核心问题是：**能否在满足车辆运动学约束的同时，把搜索开销控制在可承受的范围内？**

![动态示例](results/animation.gif)

两种启发式函数以相同的速度进行搜索。右侧了解墙壁分布的启发式只需扩展五分之一的节点就能找到路径并率先出发。

## 2. 问题定义

- **输入**：障碍物地图、起点位姿 $(x, y, \theta)$、终点位姿
- **输出**：满足最小转弯半径约束且无碰撞的位姿序列
- **假设**：障碍物静止，且车速足够低，轮胎不发生侧滑

碰撞检测时，用 3 个半径为 1.3 m 的圆盘覆盖车身轮廓。

| 符号 | 含义 |
| --- | --- |
| $R$ | 规划使用的最小转弯半径 |
| $L$ | 轴距（2.7 m） |
| $\delta_{p}$ | 规划使用的最大转向角（ $30^\circ$） |
| $\sigma$ | 单步运动基元的有符号弧长（倒车为负） |
| $\kappa$ | 曲率：取 $-1/R$、 $0$ 或 $1/R$ 之一 |
| $r_c$ | 覆盖车身的圆盘半径（1.3 m） |

## 3. 公式推导

**第 1 步：确定转弯半径。** 由自行车模型 $\kappa = \tan\delta / L$ 可得

$$
R = \frac{L}{\tan\delta_p} = 4.68 \text{ m} \qquad (1)
$$

车辆物理转向极限为 $35^\circ$。规划时只用到 $30^\circ$，留出 $5^\circ$ 余量供控制器修正跟踪误差。

**第 2 步：精确计算单步运动。** 曲率恒定时，车辆行驶轨迹为圆弧。连接起点和终点的弦方向恰好是首尾航向角的平均值。

$$
x' = x + c\cos\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad y' = y + c\sin\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad \theta' = \theta + \kappa\sigma \qquad (2)
$$

$$
c = \sigma\frac{\sin(\kappa\sigma/2)}{\kappa\sigma/2} \qquad (3)
$$

**第 3 步：定义代价函数。** 对倒车和频繁转向施加惩罚，使其尽量避免多余动作。

$$
\Delta g = \lvert\sigma\rvert \cdot (1 \text{ 或 } 2) + 0.3 \cdot [\text{转向或方向改变}] \qquad (4)
$$

其中倒车的代价系数为 2。

**第 4 步：使用感知障碍物的启发式函数。** 忽略航向角与转弯半径，预先从终点反向求解二维 Dijkstra，得到距离表 $h_{2D}$。

$$
h = \max(h_{euclid}, h_{2D}) \qquad (5)
$$

由于栅格路径长度最多可能比真实路径多出 8.2%（参见 [A\*](../01_astar/README.zh.md) 式 (5)），实现中将查表值除以 1.082 并减去一个栅格宽度，以降低高估风险。

**第 5 步：精确到达终点。** 仅靠固定步长推进无法精确落在终点位姿上。因此，在搜索扩展过程中会定期尝试连接一条到终点的 **Dubins 曲线**（圆弧-直线-圆弧），若无碰撞则立即结束搜索。

## 4. 分析与预测

仅靠前进完成掉头需要多大空间？当车头正对墙壁并以最大转向角转弯时，后轴沿半径为 $R$ 的圆运动，而前轴划出更外侧的圆。到墙壁所需的最小距离为

$$
d_{min} = \sqrt{R^2 + L^2} + r_c = 5.40 + 1.30 = 6.70 \text{ m} \qquad (6)
$$

> **预测**
> 1. 感知障碍物的启发式函数能够大幅减少扩展节点数。
> 2. 当距墙距离小于 6.70 m 时，仅靠前进无解；允许倒车后则存在可行解。
> 3. Hybrid A\* 路径的跟踪误差小于 A\* 路径。

## 5. 实现

[hybrid_astar.py](hybrid_astar.py) 中与 A\* 不同的核心在于邻域扩展部分。

```python
for direction, turn in primitives:
    s = direction * np.array([0.5, 1.0, ARC])
    x, y, yaw = advance(pose, turn / RADIUS, s)                            # 式 (2), (3)
    arc = np.column_stack([x, y, np.broadcast_to(yaw, s.shape)])
    if world.car_clearance(*arc.T).min() <= 0.0:
        continue
    new = cost + ARC * (1.0 if direction > 0 else REVERSE_COST)            # 式 (4)
```

用于区分节点是否已访问的栅格分辨率为 1 m × 1 m × $15^\circ$。每个栅格内只保留一个位姿，因此**不保证全局最优性**——这正是“hybrid（混合）”的代价。

Dubins 曲线实现在 [dubins.py](dubins.py) 中。在 500 对随机位姿测试中，终点误差均不超过 $10^{-13}$。

## 6. 实验

**实验条件**：与 [A\*](../01_astar/README.zh.md) 相同的地图，单步运动长度 1.5 m。完整数据见 [results/tables.md](results/tables.md)。

### 6.1 感知障碍物的启发式

![搜索对比](results/search.png)

| 条件 | 扩展节点数 | 路径长度 [m] | 用时 [s] |
| --- | ---: | ---: | ---: |
| 直线距离启发式 | 10696 | 90.6 | 9.1 |
| 感知障碍物启发式 | 2071 | 88.0 | 1.8 |

预测 1 成立，扩展节点数减少为原来的 1/5。仅使用直线距离会把搜索引向墙后的死胡同。

### 6.2 掉头所需空间

将起点逐步前移，令车辆正对墙壁出发。

| 到墙壁的距离 [m] | 6.0 | 6.2 | 6.4 | 6.6 | 6.8 | 7.0 |
| --- | --- | --- | --- | --- | --- | --- |
| 仅前进是否找到解 | 无 | 无 | 无 | 无 | 有 | 有 |

临界点位于 6.6 m 与 6.8 m 之间，与式 (6) 给出的 6.70 m 一致。当距离为 5 m 时，如果允许倒车，算法会找到先略微后退再掉头驶出的路径（见上图右侧）。

### 6.3 车辆能否真正跟踪该路径

![跟踪对比](results/tracking.png)

在 3 m/s 车速下使用 [Pure Pursuit](../../02_control/02_pure_pursuit/README.zh.md) 分别跟踪两条路径。

| 路径 | 横向误差 RMS [m] | 最大横向误差 [m] | 行驶中最小安全余量 [m] |
| --- | ---: | ---: | ---: |
| A\* | 0.480 | 1.924 | **-0.10（碰撞）** |
| Hybrid A\* | 0.126 | 0.278 | 0.59 |

预测 3 成立。尽管 A\* 在规划时已将障碍物膨胀了 2 m，车辆依然发生了碰撞，因为车体无法跟上路径拐角并向外侧偏出 1.9 m。**无碰撞的路径并不等于无碰撞的行驶。**

**小结**：将车辆模型纳入搜索会增加单步计算开销，但优秀的启发式函数能够弥补大部分成本。

## 7. 局限性

- **路径存在蛇形摆动**：由于只有三种转向选择，即使在直线路段也可能左右摆动。实际应用中通常会结合[路径优化](../05_path_optimization/README.zh.md)进行平滑。
- **曲率不连续**：从直线段切换到圆弧段时方向盘需要瞬时转动，因此仅适用于低速场景。
- **未考虑时间维度**：无法躲避动态障碍物。

## 8. 自测题

1. 如果规划时把 $35^\circ$ 的最大转向极限全部用满，会出现什么问题？

<details><summary>答案</summary>

在最急的弯道处，控制器将没有多余的转向余量来进一步加大转角。一旦车辆向外偏离，就无法修正回来，从而丧失规划中的安全裕度。

</details>

2. 如果将末端连接曲线从 Dubins 替换为 Reeds-Shepp，会有什么变化？

<details><summary>答案</summary>

Reeds-Shepp 曲线包含倒车段。对于泊车等需要在末端倒车入库的目标，搜索能够更早结束。

</details>

## 参考文献

**论文**

1. D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1177/0278364909359210), International Journal of Robotics Research, 2010 ([开放获取版本](https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf))<br>阐述如何结合两种启发式函数的核心论文（开放获取链接为 2008 年先行论文）。
2. J. A. Reeds, L. A. Shepp, [Optimal Paths for a Car that Goes Both Forwards and Backwards](https://doi.org/10.2140/pjm.1990.145.367), Pacific Journal of Mathematics, 1990<br>允许前进与倒车时最短路径的原始文献。
3. L. E. Dubins, [On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents](https://doi.org/10.2307/2372560), American Journal of Mathematics, 1957<br>证明仅前进时最短路径由圆弧和直线段组成的原始文献。

**延伸阅读**

- D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, *Practical Search Techniques in Path Planning for Autonomous Driving*, AAAI Workshop, 2008
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) 中的 Hybrid A\* 示例
