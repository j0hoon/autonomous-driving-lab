<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IMM 跟踪与短期预测

> **一句话总结**：为每种运动模式各配一个滤波器，谁能更好吻合测量值，就更相信谁。
>
> **名称由来**：IMM = Interacting Multiple Model，交互多模型
>
> **缩写**：RMSE（Root Mean Square Error，均方根误差） · NEES（Normalized Estimation Error Squared，归一化估计误差平方） · IDM（Intelligent Driver Model，智能驾驶员模型） · MOBIL（Minimizing Overall Braking Induced by Lane changes，最小化换道引起的整体制动） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[Kalman Filter（卡尔曼滤波）](../../04_estimation/01_kalman_filter/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 06_prediction/01_imm/run.py`
>
> **亲自体验**：[可在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/imm/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/06_prediction/01_imm/README.md)

![IMM 的一步流程](../../assets/figures/imm_cycle.svg)

## 1. 直观理解

第 04 章的滤波器估计的是自车的位置。自车可以直接测量方向盘和车轮转速，但其他车辆不行。我们能看到的只有带有噪声的模糊位置，无法直接得知对方驾驶员打算做什么。

如果假设对方一直直行，在直行阶段会非常准确，但车辆一旦开始转弯就会出现巨大偏差；反之，如果允许任意运动，直行时也会不断抖动。IMM 不做单一选择。**它同时运行直行、左转和右转三个滤波器**，并根据各自吻合测量结果的程度来分配概率。

这个概率同时也体现了周围车辆的意图。由此引出两个问题：**能多快识别出转弯？又据此能预测多少秒后的位置？**

![动态示例](results/animation.gif)

灰线是只假设直行的滤波器预测的未来 2 秒轨迹，蓝线是 IMM 的预测。当车辆开始转弯时，柱状图中的概率随之转移，蓝线也会跟着弯曲。

## 2. 问题定义

- **输入**：每 0.1 s 到达一次的目标车辆位置（噪声 0.4 m）
- **输出**：位置与速度、各运动模式的概率、几秒后的预测位置
- **假设**：预先知道候选转弯角速度，也知道每个测量值属于哪辆车

| 符号 | 含义 | 取值 |
| --- | --- | --- |
| $x$ | 状态：2 个位置分量与 2 个速度分量 | |
| $F_j$ | 模型 $j$ 的运动矩阵，角速度为 0、0.4、-0.4 rad/s | |
| $\mu_j$ | 模型 $j$ 的概率 | |
| $p_{ij}$ | 单步内从模型 $i$ 切换到模型 $j$ 的概率 | 切换概率之和为 0.02 |
| $z$ | 测量位置 | |
| $S_j$ | 模型 $j$ 预测的测量协方差 | |
| $T$ | 时间间隔 | 0.1 s |

## 3. 公式推导

**第 1 步：为每种运动建立线性模型。** 若将转弯角速度 $\omega$ 视为已知，圆周运动同样是线性的。

$$
F = \begin{bmatrix} 1 & 0 & \frac{\sin\omega T}{\omega} & -\frac{1-\cos\omega T}{\omega} \\
0 & 1 & \frac{1-\cos\omega T}{\omega} & \frac{\sin\omega T}{\omega} \\
0 & 0 & \cos\omega T & -\sin\omega T \\
0 & 0 & \sin\omega T & \cos\omega T \end{bmatrix} \qquad (1)
$$

**第 2 步：混合（交互）。** 如果车辆现在正在转弯，前一刻它可能还在直行。因此滤波器 $j$ 从混合后的状态出发，权重表示“若当前处于模式 $j$，上一时刻最可能处于哪个模式”的概率。

$$
c_j = \sum_i p_{ij}\mu_i, \qquad \mu_{i|j} = \frac{p_{ij}\mu_i}{c_j}, \qquad \bar{x}_j = \sum_i \mu_{i|j} x_i \qquad (2)
$$

协方差混合时，需在各滤波器协方差的基础上加上均值之间的差异项。

**第 3 步：各自滤波并打分。** 每个滤波器各自执行一步卡尔曼滤波。预测与测量之差 $\nu_j$ 越小，概率越高。

$$
\mu_j \propto c_j \frac{1}{\sqrt{|S_j|}} \exp\left(-\frac{1}{2}\nu_j^T S_j^{-1}\nu_j\right) \qquad (3)
$$

**第 4 步：融合输出。** 状态输出是按概率加权的平均值；未来预测则是将各模型状态通过式 (1) 向前推演后再做加权平均。

$$
\hat{x} = \sum_j \mu_j x_j \qquad (4)
$$

第 2 步让滤波器之间彼此混合，这正是名称中“交互（Interacting）”的由来。如果没有这一步，在长直道行驶期间，转弯滤波器的状态就会偏离到错误的位置，等真正转弯时便无法使用。

## 4. 分析与预测

**直行滤波器在转弯时会产生恒定滞后。** 车辆在转弯时存在持续的横向加速度 $a = v\omega$，而直行模型对此一无所知。对于稳态增益为 $\alpha, \beta$ 的滤波器（参见 [Kalman Filter（卡尔曼滤波）](../../04_estimation/01_kalman_filter/README.zh.md) 中的式 (6)），其稳态滞后为

$$
e = \frac{(1 - \alpha)T^2 a}{\beta} \qquad (5)
$$

增大假设的过程噪声可以减小滞后，但代价是直行时的抖动 $\sigma_z\sqrt{\alpha}$ 会随之增大。

**识别所需时间就是证据累积的时间。** 从开始转弯经过 $t$ 秒后，直行模型的预测会偏离 $at^2/2$。将式 (3) 的指数项累加到时刻 $t$，两模型之间的对数概率差为 $a^2t^5/(40TS)$。当该值超过初始先验劣势 $\ln(1/p)$ 的那一刻，权重就会发生反转。

$$
t^\ast = \left(\frac{40 T S \ln(1/p)}{a^2}\right)^{1/5} \qquad (6)
$$

其中 $p$ 是从直行切换到左转的概率。由于存在 **5 次方根**，它对几乎所有取值都不太敏感。

> **预测**
> 1. 仅靠单个直行滤波器，无论如何调节噪声参数，都无法兼顾直行与转弯表现。
> 2. 0.4 rad/s 的转弯大约在 0.7～0.9 s 内即可识别；即使把切换概率降低一万倍，延迟也只会增加约 0.2 s。
> 3. IMM 的预测假设“当前运动将持续下去”。这适用于持续转弯的车辆，但对于换道车辆，其表现反而不如直行假设。

## 5. 代码实现

下面代码对应 [imm.py](imm.py) 中 `step` 函数的混合与打分部分。

```python
expected = self.weights @ self.stay                                     # 式 (2) 中的 c_j
mixing = self.stay * self.weights[:, None] / expected
mean = mixing.T @ self.x
...
likelihood[j] = -0.5 * (gap @ np.linalg.solve(S, gap) + np.log(np.linalg.det(S)))
...
weights = expected * np.exp(likelihood - likelihood.max())              # 式 (3)
self.weights = weights / weights.sum()
```

先减去最大值是为了数值计算稳定性。如果三个模型同时严重偏离，指数项会全部下溢为 0，从而导致除以 0 的错误。

## 6. 实验

**条件**：车速 10 m/s，转弯角速度 0.4 rad/s（横向加速度 4 m/s²）。完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 单一参数值无法兼顾

用直行滤波器观察一辆缓慢持续转弯（0.05 rad/s）的车辆。

| 假设的加速度噪声 [m/s²] | 预测：转弯滞后 [m] | 实测 [m] | 直行抖动 [m] |
| ---: | ---: | ---: | ---: |
| 0.3 | 0.627 | 0.627 | 0.136 |
| 1 | 0.179 | 0.179 | 0.179 |
| 4 | 0.040 | 0.040 | 0.240 |

结果与式 (5) 完全吻合。压低一端，另一端就会上升。

![精度对比](results/accuracy.png)

按照直行 6 s、转弯 4 s、直行 6 s 的轨迹重复实验 200 次。误差统计已剔除初始自适应阶段。

| 滤波器 | 直行阶段 RMSE [m] | 转弯阶段 RMSE [m] | 直行阶段 NEES | 转弯阶段 NEES |
| --- | ---: | ---: | ---: | ---: |
| 直行模型，小噪声 | 0.174 | 3.434 | 2.1 | **2343** |
| 直行模型，大噪声 | 0.301 | 0.441 | 2.1 | 6.3 |
| IMM | 0.201 | **0.243** | 1.9 | 2.6 |

预测 1 成立。IMM 在直行时接近稳重的低噪声滤波器，而在转弯时优于两者。由于状态维数为 4，诚实一致的滤波器其 NEES 应为 4。小噪声直行滤波器在转弯时偏差达 3.4 m，却依然盲目自信。当然这并非没有代价：从图中可以看到，每当转弯开始和结束的瞬间，IMM 的误差都会短暂尖峰上升。

### 6.2 多快能识别出转弯

![识别延迟](results/delay.png)

| 单步模型切换概率 | 预测 [s] | 实测均值 [s] | 标准差 [s] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.67 | 0.58 | 0.22 |
| 0.01 | 0.75 | 0.79 | 0.11 |
| 0.001 | 0.81 | 0.86 | 0.09 |
| 0.00001 | 0.89 | 0.98 | 0.08 |

预测 2 成立。将切换概率降低一万倍，延迟仅增加了 0.4 s；虽然比预测的 0.2 s 略大，但依然很小。概率为 0.1 时看似更快并不是好事：只要测量值偶然向左跳动就会被判定为转弯，因此较早命中的结果里混入了误报，这正是标准差翻倍的原因。

接近 1 s 的延迟很难进一步压缩。在这段时间里，对方车辆已经行驶了 10 m。因此，安全车距中必须把识别对方意图所需的时间也考虑进去。

### 6.3 能预测多少秒后的位置

| 场景 | 滤波器 | 1 秒后 [m] | 2 秒后 [m] | 3 秒后 [m] |
| --- | --- | ---: | ---: | ---: |
| 持续转弯车辆 | 直行模型，小噪声 | 11.79 | 22.75 | 36.32 |
| 持续转弯车辆 | 直行模型，大噪声 | 3.94 | 11.29 | 22.02 |
| 持续转弯车辆 | IMM | **0.52** | **1.31** | **2.47** |
| 换道车辆 | 直行模型，小噪声 | 2.28 | 2.38 | **2.13** |
| 换道车辆 | 直行模型，大噪声 | **1.16** | **1.79** | 2.74 |
| 换道车辆 | IMM | 2.11 | 5.73 | 11.12 |

预测 3 成立。面对持续转弯车辆时，IMM 对 3 秒后位置的预测误差控制在 2.5 m 以内；但在换道车辆上情况恰恰相反：看到短暂转动方向盘，它就预测车辆会一直转下去，结果偏离了 11 m，反而是反应最迟钝的滤波器预测得最准。

**小结**：IMM 回答的是“它现在正在做什么”。而“它接下来要做什么”是另一个问题，一旦预测超过 1 秒，就必须结合车道线与其他车辆共同判断。

## 7. 局限性

- **无法处理候选之外的运动**：如果实际转弯角速度与候选模型不同，预测就会偏离。你可以在视图中将其改成 0.15 亲自验证。
- **不了解道路信息**：这正是换道场景失效的原因。需要假设对方车辆沿着车道行驶，或者引入像 [IDM 与 MOBIL](../02_idm_mobil/README.zh.md) 这样的驾驶员规则。前一种方法会在 [全栈集成驾驶](../../07_integration/01_full_stack/README.zh.md) 中使用。
- **仅考虑单车**：面对多辆车时，首先必须解决哪条测量值属于哪辆车的数据关联问题。

## 8. 思考题

1. 如果将测量噪声放大为原来的 2 倍，识别转弯的时间大约会变为原来的多少倍？

<details><summary>答案</summary>

由于 $S$ 几乎变为原来的 4 倍，根据式 (6)，识别时间会变为原来的 $4^{1/5} \approx 1.32$ 倍。

</details>

2. 如果把模型切换概率设为 0，会发生什么情况？

<details><summary>答案</summary>

混合步骤消失，三个滤波器各自独立运行。长距离直行后，转弯滤波器的概率会衰减到无法恢复的极小值，其状态也会严重偏离真实情况。即使之后开始转弯，也无法重新激活。

</details>

## 参考资料

**论文**

1. H. A. P. Blom, Y. Bar-Shalom, [The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients](https://doi.org/10.1109/9.1299), IEEE Transactions on Automatic Control, 1988<br>IMM 的奠基论文，提出了式 (2) 中的交互混合步骤。
2. N. Kaempchen, K. Weiss, M. Schaefer, K. C. J. Dietmayer, [IMM Object Tracking for High Dynamic Driving Maneuvers](https://doi.org/10.1109/IVS.2004.1336491), IEEE Intelligent Vehicles Symposium, 2004<br>将 IMM 应用于高动态机动前车跟踪的典型案例。
3. E. Mazor, A. Averbuch, Y. Bar-Shalom, J. Dayan, [Interacting Multiple Model Methods in Target Tracking: A Survey](https://doi.org/10.1109/7.640267), IEEE Transactions on Aerospace and Electronic Systems, 1998<br>系统综述了目标跟踪中模型集选择方法及各种 IMM 变体。
