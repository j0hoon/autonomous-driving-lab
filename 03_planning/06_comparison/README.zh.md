<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 规划器综合对比

> **一句话总结**：使用同一车辆模型和同一控制器实际跟踪 5 种规划器生成的路径，并进行对比。
>
> **缩写说明**：RRT（Rapidly-exploring Random Tree，快速扩展随机树）· QP（Quadratic Programming，二次规划）· LQR（Linear Quadratic Regulator，线性二次调节器） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[A\*](../01_astar/README.zh.md)、[Hybrid A\*](../02_hybrid_astar/README.zh.md)、[RRT\*](../03_rrt_star/README.zh.md)、[Frenet Lattice](../04_frenet_lattice/README.zh.md)、[基于优化的路径规划](../05_path_optimization/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 03_planning/06_comparison/run.py`
>
> **在线交互**：[在浏览器中调参体验的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/planning_comparison/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/03_planning/06_comparison/README.md)

## 1. 对比内容

| 规划器 | 搜索方式 | 车辆转向限制 | 最优性 | 适用环境 |
| --- | --- | --- | --- | --- |
| A\* | 网格 | 不考虑 | 网格内最优 | 开放空间、粗略路径 |
| RRT\* | 随机采样 | 不考虑 | 样本无穷多时最优 | 高维空间 |
| Hybrid A\* | 运动基元网格 | 满足 | 无保证 | 停车场、低速场景 |
| Frenet Lattice | 预设候选轨迹 | 检查并过滤 | 候选集内最优 | 道路 |
| QP | 连续优化 | 通过二阶导数限制 | 走廊内最优 | 道路 |

![动态示例](results/animation.gif)

虚线为规划路径，实线为使用 Pure Pursuit 实际行驶的轨迹。在 A\* 的折角处车辆发生了较大偏离。

## 2. 公平对比方法

如果只比较规划路径的长度，车辆根本无法跟踪的路径反而会占优。因此，所有路径均以**实际闭环跟踪结果**来评估。

- 不强行将适用环境不同的规划器放在同一赛道上排名，而是划分为开放空间与道路两类场景。
- 同时采用 [Pure Pursuit](../../02_control/02_pure_pursuit/README.zh.md) 和 [LQR](../../02_control/04_lqr/README.zh.md) 两种控制器，以避免得出仅对单一控制器有利的结论。
- 车辆采用包含转向延迟与转向限幅的统一模型，并朝向路径起点航向角出发。

完整数据表见 [results/tables.md](results/tables.md)。

## 3. 开放空间

![开放空间](results/open_space.png)

2 道墙体，车速 3 m/s。A\* 和 RRT\* 在将障碍物膨胀 2 m 后进行规划。

| 规划器 | 规划时间 [ms] | 长度 [m] | Pure Pursuit 最大横向误差 [m] | LQR 最大横向误差 [m] | 最小余量 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| A\* | 48 | 87.9 | 1.924 | 5.397 | **-0.10 / -1.86（碰撞）** |
| RRT\* | 550 | 84.5 | 0.432 | 2.909 | 1.02 / 1.54 |
| Hybrid A\* | 916 | 85.4 | **0.278** | **2.031** | 0.59 / 0.60 |

- **速度最快的 A\* 路径在两种控制器下均发生了碰撞**，原因在于其 $90^\circ$ 的尖锐拐角。
- RRT\* 的路径同样存在折角，但转角较为平缓，因此 Pure Pursuit 能够以圆滑切角的方式顺利通过。该结果基于单个随机种子，具体数值会随采样而变化。
- LQR 的误差远大于 Pure Pursuit。由于 LQR 仅参考**当前位置的曲率**，面对急弯时反应滞后，随后触及 $35^\circ$ 转向限幅而无法挽回；具有前瞻距离的 Pure Pursuit 则会提前开始转向。

此处 Hybrid A\* 仅允许前进，因为本实验中的控制器仅支持前向行驶。

## 4. 道路

![道路](results/road.png)

3 个障碍物，车速 10 m/s。

| 规划器 | 规划时间 [ms] | 最大曲率 [1/m] | Pure Pursuit 最大横向误差 [m] | LQR 最大横向误差 [m] | 最小余量 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lattice | 581（全程总计） | 0.015 | **0.057** | **0.293** | 0.28 / 0.16 |
| QP | 124（8 个 QP） | 0.040 | 0.120 | 0.539 | **0.54 / 0.37** |

两种规划器在两种控制器下均安全完成了全程行驶，但表现各有侧重。

- **Lattice** 轨迹更平缓，但距离障碍物更近。规划时预留了 0.3 m 的安全余量，叠加跟踪误差后在 LQR 下缩小至 0.16 m。
- **QP** 倾向于尽快回到参考路径，因此曲率更大，但安全余量更充裕，因为其构造的矩形可行驶走廊甚至避开了障碍物的圆形边缘。

两者的规划时间难以直接对比：Lattice 统计的是每 0.2 s 重规划一次的累计时间（单次约 6 ms），而 QP 是一次性规划整条道路的耗时。

## 5. 结论

1. **规划的安全余量必须大于跟踪误差。** A\* 因未能满足这一点而发生碰撞，Lattice 也因跟踪误差损失了近一半的安全余量。
2. **规划器与控制器不能割裂选择。** 即使是同一条路径，不同控制器下的最大横向误差也相差 3～7 倍。
3. **车辆模型必须在某个环节中加以考虑。** 要么融入搜索过程（Hybrid A\*），要么用于筛选候选轨迹（Lattice），要么作为约束写入优化（QP）。否则控制器就会为此付出代价。

| 场景 | 推荐方案 |
| --- | --- |
| 停车场等无结构低速空间 | Hybrid A\* 后接 QP 平滑 |
| 有车道线的道路、需要快速响应 | Frenet Lattice |
| 有车道线的道路、狭窄通道 | 先选定行驶走廊，再用 QP |
| 高维空间或难以将地图网格化时 | RRT\* |

## 6. 实验

- 障碍物为静态障碍物。动态障碍物需要预测以及时间维度上的规划。
- 每类环境仅包含一个测试场景，不能仅凭微小的数值差异排定名次。
- 控制器未针对本实验重新调参。重新调参或许可以减小 LQR 的误差，但转向限幅依然存在。
- 假设能够精确获取车辆位姿。
- 计算时间为单台 PC 上 Python 代码的运行耗时，仅作相对大小参考。

## 参考资料

**论文**

1. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([公开预印本](https://arxiv.org/abs/1604.07446))<br>从理论上对比规划器完备性、最优性与计算复杂度的综述。
2. D. González, J. Pérez, V. Milanés, F. Nashashibi, [A Review of Motion Planning Techniques for Automated Vehicles](https://doi.org/10.1109/TITS.2015.2498841), IEEE Transactions on Intelligent Transportation Systems, 2016<br>将规划方法划分为图搜索、采样、插值与优化四大类的综述。
3. M. Althoff, M. Koschi, S. Manzinger, [CommonRoad: Composable Benchmarks for Motion Planning on Roads](https://doi.org/10.1109/IVS.2017.7995802), IEEE Intelligent Vehicles Symposium, 2017<br>通过固定车辆模型、代价函数与场景实现公平基准测试的方法。
