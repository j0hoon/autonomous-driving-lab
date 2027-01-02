<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 控制器综合对比

> **一句话总结**：在相同的车辆、相同的道路和相同的调参流程下对比 5 种控制器。
>
> **缩写**：PID（Proportional-Integral-Derivative，比例-积分-微分）· LQR（Linear Quadratic Regulator，线性二次调节器）· MPC（Model Predictive Control，模型预测控制）· RMS（Root Mean Square，均方根） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **先修阅读**：[PID](../01_pid/README.zh.md)、[Pure Pursuit](../02_pure_pursuit/README.zh.md)、[Stanley](../03_stanley/README.zh.md)、[LQR](../04_lqr/README.zh.md)、[MPC](../05_mpc/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 02_control/06_comparison/run.py`（约 1~2 分钟）
>
> **在线试玩**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/control_comparison/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/02_control/06_comparison/README.md)

## 1. 对比内容

| 控制器 | 使用的信息 | 曲率利用 | 约束感知 | 调参对象 |
| --- | --- | --- | --- | --- |
| PID | 横向误差 | 无 | 无 | $k_p, k_i, k_d$ |
| Pure Pursuit | 前方的一个目标点 | 间接 | 无 | $l_d$ |
| Stanley | 前轮误差与航向角 | 间接 | 无 | $k$ |
| LQR | 误差状态 | 当前位置 | 无 | $q, r$ |
| MPC | 误差状态、未来预测 | 前方 1.5 秒 | 转向角、转向角速度 | $q, r$ |

![动态示例](results/animation.gif)

这是仅在无初始误差工况下调参后，从偏离路径 3 m 处出发的运行效果。PID、Pure Pursuit 和 LQR 偏离了路径，Stanley 缓慢回归，而 MPC 迅速回到路径上。

## 2. 公平对比方法

控制器的对比结论很容易因调参方式不同而完全反转，因此本实验固定了调参流程。

- 所有控制器仅在**换道**道路上调参，并在未见过的 **S 形弯道** 上进行评估。
- 从给定的候选参数中选出使以下评分最低的一组，同时兼顾跟踪精度与平滑性：

$$
\text{评分} = \text{横向误差 RMS [m]} + 0.005 \times \text{转向角速度 RMS [deg/s]}
$$

共采用了两种调参方案：

| 名称 | 调参使用的初始横向误差 |
| --- | --- |
| **nominal** | 0 m |
| **robust** | 0 m 与 1 m |

车速为 10 m/s。选出的参数及完整指标见 [results/tables.md](results/tables.md)。

## 3. nominal 调参：高精度但有风险

表中数值为横向误差 RMS [m]。

| 控制器 | S 形弯道 | S 形弯道，偏离 1 m 出发 | S 形弯道，偏离 3 m 出发 |
| --- | ---: | ---: | ---: |
| PID | 0.0252 | **失败** (5.30) | **失败** (5.43) |
| Pure Pursuit | 0.0090 | 0.156 | **失败** (18.70) |
| Stanley | 0.0257 | 0.514 | 1.575 |
| LQR | 0.0002 | **失败** (9.47) | **失败** (7.84) |
| MPC | 0.0003 | 0.144 | 0.520 |

![nominal 调参结果](results/nominal.png)

只看第一列时，LQR 的精度最高。但只要偏离 1 m 出发，它就无法回到路径上。这是因为仅在无误差工况下调参时，增益被推高到了候选范围的上限，过大的增益触及了转向角速度极限。其原理见 [LQR 第 6.2 节](../04_lqr/README.zh.md#62-为什么大增益会带来危险)。

Stanley 虽然没有失败，但反过来选到了过小的增益，导致回归路径的速度非常慢。

在相同调参下能够跑好全部三个场景的，只有感知转向角速度约束的 MPC。

## 4. robust 调参：大部分问题得到解决

| 控制器 | S 形弯道 | S 形弯道，偏离 1 m 出发 | S 形弯道，偏离 3 m 出发 | S 形弯道转向角速度 RMS [deg/s] | 平均计算时间 [ms] |
| --- | ---: | ---: | ---: | ---: | ---: |
| PID | 0.0525 | 0.153 | **失败** (4.84) | 1.73 | 0.02 |
| Pure Pursuit | 0.0122 | 0.167 | 0.528 | 1.26 | 0.03 |
| Stanley | 0.0273 | 0.168 | 0.534 | 1.48 | 0.02 |
| LQR | 0.0121 | 0.160 | 0.526 | 1.39 | 0.04 |
| MPC | 0.0053 | 0.161 | 0.533 | 1.39 | 0.19 |

![robust 调参结果](results/robust.png)

仅仅在调参中加入一个 1 m 初始误差工况，LQR 和 Pure Pursuit 就都能在 3 m 偏离下成功回归。除 PID 外，各控制器从大误差处回归的性能几乎相同。此时决定性能上限的似乎不再是控制器本身，而是转向的物理极限。

在正常路径跟踪中，MPC 的误差不到次优控制器 LQR 的一半。

## 5. 结论

1. **调参条件与算法本身同样重要。** 同一个 LQR 会因调参条件不同而既可能表现最精准，也可能彻底失败。
2. **MPC 的优势与其说是精度，不如说是对调参失误的鲁棒性。** 由于将约束写入了模型，它在两种调参条件下都保持安全。
3. **Pure Pursuit 相比其简洁性而言表现非常出色。** 仅凭一个参数，就在 robust 调参下取得了接近 LQR 的精度。

| 场景 | 推荐 |
| --- | --- |
| 初次实现或低速行驶 | Pure Pursuit |
| 计算资源有限且具备精确模型时 | LQR（调参时应包含较大初始误差） |
| 接近极限工况行驶或约束至关重要时 | MPC |

## 6. 实验

- 仅测试了 10 m/s 单一车速，且采用的是无轮胎侧滑的模型。
- 假设状态完全准确已知，未考虑测量噪声和状态估计误差。
- LQR 和 MPC 的模型完全掌握仿真车辆的真实参数；在实际车辆上，这一优势会有所减弱。
- PID 没有曲率前馈；若加入曲率前馈，S 形弯道的跟踪误差有望减小。
- 计算时间是在单台 PC 上运行 Python 代码测得的，因此仅作相对大小参考。

## 参考资料

**论文**

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>在相同条件下对比 Pure Pursuit、Stanley 与 LQR 系列控制器的报告，与本文结构最为相近。
2. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([免费公开版](https://arxiv.org/abs/1604.07446))<br>以表格形式汇总各类控制器的假设模型与稳定性条件的综述。
3. A. Sorniotti, P. Barber, S. De Pinto, [Path Tracking for Automated Driving: A Tutorial on Control System Formulations and Ongoing Research](https://doi.org/10.1007/978-3-319-31895-0_5), Automated Driving, Springer, 2016<br>分步骤讲解控制器数学公式的教程。
