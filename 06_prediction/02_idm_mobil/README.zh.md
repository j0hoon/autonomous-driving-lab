<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IDM 与 MOBIL

> **一句话总结**：根据与前车的间距决定加速度（IDM），并通过权衡自身收益与他人损失来决定是否换道（MOBIL）。
>
> **名称解析**：IDM = Intelligent Driver Model，智能驾驶员模型 · MOBIL = Minimizing Overall Braking Induced by Lane changes，最小化换道引起的总制动
>
> **缩写**：CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[IMM 跟踪与短期预测](../01_imm/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e .` 后运行 `python 06_prediction/02_idm_mobil/run.py`
>
> **在线体验**：[在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/idm_mobil/?lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/06_prediction/02_idm_mobil/README.md)

![IDM 与 MOBIL 关注的物理量](../../assets/figures/idm_mobil.svg)

## 1. 直观理解

上一章中的周围车辆只是按既定轨迹行驶。然而现实中的驾驶员**会做出反应**：有人加塞就会踩刹车，前方空旷就会加速。要如此刻画他车行为，就需要一套驾驶员行为规则。

IDM 是两种意愿的叠加：既想开到期望车速，又想与前车保持安全距离。公式只有一行，参数也只有五个。但正是这条简单的规则，却能重现现实中的交通拥堵——既没有事故也没有施工，道路却无缘无故堵起来的现象。

核心问题是：**当所有人都遵守完全相同的规则时，拥堵为何产生，又是什么消除了它？**

![动态示例](results/animation.gif)

同一条环形道路上行驶着相同数量的车辆。左侧驾驶员反应偏慢，右侧则更敏捷。初始时仅有一辆车略微向前错开，红点表示停下的车辆。

## 2. 问题定义

- **输入**：自车速度 $v$、与前车的间距 $s$、前车速度 $v_l$；换道决策还需用到相邻车道的前后车辆信息
- **输出**：加速度、是否换道
- **假设**：无反应延迟，换道在瞬间完成

| 符号 | 含义 | 取值 |
| --- | --- | --- |
| $v_0$ | 期望速度 | 30 m/s |
| $T$ | 期望车头时距 | 1.2 s |
| $a$ | 最大加速度，越小代表驾驶越舒缓 | 0.6~2.5 m/s² |
| $b$ | 舒适减速度 | 1.5 m/s² |
| $s_0$ | 静止最小间距 | 2 m |
| $p$ | 礼让系数，他人损失折算为自身损失的倍率 | 0~1 |
| $b_{safe}$ | 允许新后车承受的最大安全减速度 | 3 m/s² |

## 3. 公式推导

**第 1 步：确定期望间距。** 在静止最小间距的基础上加上时距对应的距离，若正在逼近前车，再叠加制动所需的距离。

$$
s^\ast = s_0 + vT + \frac{v(v - v_l)}{2\sqrt{ab}} \qquad (1)
$$

**第 2 步：合并两种意愿。** 越接近期望速度，或实际间距比期望间距越窄，加速度就越小。

$$
\dot{v} = a\left[1 - \left(\frac{v}{v_0}\right)^4 - \left(\frac{s^\ast}{s}\right)^2\right] \qquad (2)
$$

所有车辆均以相同速度匀速行驶时，有 $\dot{v} = 0$，由此可解出平衡间距：

$$
s_e(v) = \frac{s_0 + vT}{\sqrt{1 - (v/v_0)^4}} \qquad (3)
$$

**第 3 步：追踪微小扰动。** 在式 (3) 的平衡点附近对式 (2) 进行线性化。记加速度对间距、自车速度和接近速度的偏导数分别为 $f_s > 0$、 $f_v < 0$、 $f_\Delta < 0$。若前车速度以角频率 $\omega$ 振荡，自车速度将以如下增益随之振荡：

$$
|G(\omega)|^2 = \frac{f_s^2 + f_\Delta^2\omega^2}{(f_s - \omega^2)^2 + (f_v + f_\Delta)^2\omega^2} \qquad (4)
$$

**第 4 步：设定换道条件。** 首先必须满足安全条件：自车并入后，新后车的加速度 $\tilde{a}_n$ 必须满足

$$
\tilde{a}_n \ge -b_{safe} \qquad (5)
$$

其次必须有净收益。记 $c$ 为自车， $n$ 为新后车， $o$ 为原后车，带波浪线表示换道后的值：

$$
(\tilde{a}_c - a_c) + p\left[(\tilde{a}_n - a_n) + (\tilde{a}_o - a_o)\right] > 0.2 \qquad (6)
$$

由于只比较加速度，MOBIL 可以与任何跟驰模型配合使用。

## 4. 分析与预测

**增益大于 1 时拥堵就会放大。** 增益 1.04 看似微不足道，但经过 40 辆车后就会放大为 $1.04^{40} \approx 4.8$ 倍。在低频极限（ $\omega \to 0$）下求解式 (4)，即可得到所有扰动逐渐衰减的队列稳定性条件：

$$
f_v^2 + 2f_vf_\Delta \ge 2f_s \qquad (7)
$$

这说明对速度的响应必须显著大于对间距的响应 $f_s$。增大 $a$ 时，不等式左侧接近按平方增长，而右侧仅线性增长，因此**驾驶越敏捷，车流越稳定**。

**MOBIL 的安全性由式 (5) 直接保证。** 换道瞬间后车的减速度绝不会超过 $b_{safe}$。

> **预测**
> 1. 在 10 m/s 时，若 $a$ 小于 1.40 m/s²，扰动就会放大；车速越快，这一临界值越低。
> 2. 在 22 辆车组成的环形道路上，当 $a = 0.6$ 时会自发形成拥堵，平均速度低于均匀行驶时的速度；当 $a = 2.5$ 时则不会拥堵。
> 3. 增大礼让系数 $p$ 会减少换道次数，并提高整体平均速度。

## 5. 实现

[idm.py](idm.py) 的核心只有式 (1) 和式 (2) 两个公式。

```python
def idm(v, gap, v_lead, p=Driver()):
    wanted_gap = p.min_gap + np.maximum(0.0, v * p.headway + v * (v - v_lead) / (2.0 * np.sqrt(p.accel * p.brake)))  # 式 (1)
    return p.accel * (1.0 - (v / p.wanted_speed) ** 4 - (wanted_gap / gap) ** 2)                                     # 式 (2)
```

[mobil.py](mobil.py) 会针对每辆车计算四个邻近车辆在“保持原车道”与“换道后”两种情况下的加速度。

```python
pushed = self.accel(new_follower, i)
if pushed < -rule.safe_brake:                                                        # 式 (5)
    return False, pushed
gain = self.accel(i, new_lead) - self.accel(i, lead)
others = pushed - self.accel(new_follower, new_lead) + self.accel(follower, lead) - self.accel(follower, i)
return gain + rule.politeness * others > rule.threshold, pushed                      # 式 (6)
```

## 6. 实验

完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 每经过一辆车放大多少倍

![扰动增益](results/gain.png)

实验条件为 10 m/s、 $a = 0.6$。令头车速度产生 0.05 m/s 的周期性波动，并对比相邻两车的响应。

| 波动周期 [s] | 预测增益 | 实测 |
| ---: | ---: | ---: |
| 10 | 0.629 | 0.636 |
| 20 | 0.942 | 0.946 |
| 30 | 1.029 | 1.031 |
| 45 | 1.042 | 1.043 |
| 90 | 1.018 | 1.019 |

式 (4) 与实测完全吻合。高频波动会迅速衰减，**只有缓慢的波动会留存并不断放大**。右图中，头车减速 1 m/s 后再恢复。最初几辆车几乎没有变化，但传到第 20 辆车时波动已增至 1.31 m/s，到第 40 辆车时达到 1.86 m/s。最前面的驾驶员完全不知道自己引发了什么。

### 6.2 需要多敏捷才能稳定

![稳定性边界](results/stability.png)

对 100 辆车组成的环形车队施加轻微扰动，并在 40 分钟后观察扰动是否放大。

| 速度 [m/s] | 预测：保持稳定的 $a$ [m/s²] | 实测 [m/s²] |
| ---: | ---: | ---: |
| 5 | 1.45 | 1.41 |
| 10 | 1.40 | 1.35 |
| 15 | 1.19 | 1.14 |
| 20 | 0.77 | 0.74 |
| 25 | 0.31 | 0.30 |

预测 1 成立。实测临界值偏低 3%~5% 是因为环形道路周长有限：式 (7) 针对的是无限长的波长，而环道容纳不下那么长的波。

### 6.3 无缘无故的拥堵

![环形道路](results/ring.png)

周长 260 m 的环形道路上共有 22 辆车，初始时仅将其中一辆车向前移动 1 m。

| $a$ [m/s²] | 均匀行驶速度 [m/s] | 实际平均速度 [m/s] | 速度范围 [m/s] | 拥堵波移动速度 [m/s] |
| ---: | ---: | ---: | ---: | ---: |
| 0.6 | 4.43 | **2.58** | 0.00 ~ 9.14 | -2.8 |
| 2.5 | 4.43 | 4.43 | 4.43 ~ 4.43 | - |

预测 2 成立。驾驶舒缓的一组损失了 42% 的平均速度。拥堵波向与车流相反的后方传播，因为前方车辆不断驶离拥堵带的同时，后方车辆又不断追尾汇聚进来。2008 年日本用 22 辆真车在环形跑道上做的实验中，也出现了完全相同的现象。

### 6.4 换道

双车道上共行驶 24 辆车，其中 6 辆是期望速度为 18 m/s 的卡车。结果取 20 种不同初始排布的平均值， $\pm$ 表示均值的标准误。

| 规则 | 平均速度 [m/s] | 换道次数 | 换道瞬间后车最大减速度 [m/s²] | 最小间距 [m] |
| --- | ---: | ---: | ---: | ---: |
| 禁止换道 | 17.89 ± 0.01 | 0 | - | 24.7 |
| $p = 0$ | 19.56 ± 0.51 | 98 | 3.00 | 1.4 |
| $p = 0.2$ | 19.53 ± 0.53 | 62 | 3.00 | 1.5 |
| $p = 1$ | **22.20 ± 0.32** | 80 | 1.79 | 1.8 |
| $p = 0$, $b_{safe} = 9$ | 20.22 ± 0.56 | 201 | 9.00 | 0.8 |

关于速度的预测 3 在 $p = 1$ 时成立：把别人的损失看得和自己一样重时，**整体平均速度**提高了 13%。但认为换道次数会持续减少的预测并不正确：换道次数在 $p = 0.2$ 时减少，到了 $p = 1$ 时却再次增加。原因在于式 (6) 同样计入了别人的收益——当后车想开得更快时，前车会主动换道让行。 $p = 0.2$ 在速度上与完全利己的情况没有差异。

放宽安全约束会让后车以 9 m/s² 急刹、换道次数翻倍，但平均速度在误差范围内毫无变化。式 (5) 设定的上限被严格遵守，全程未发生碰撞。

**小结**：交通流不是单个驾驶员行为的简单叠加。每辆车单独看都很平稳，整个车队却可能失稳；而顾及他人的规则，最终也会让自身受益。

## 7. 局限性

- **没有反应延迟**：加入人类反应时间后，稳定边界还会进一步提高。安全距离与延迟的关系将在[安全滤波器](../../02_control/07_safety_filter/README.zh.md)中讨论。
- **假设所有驾驶员完全相同**：现实道路上混行着敏捷型与舒缓型驾驶员，需要对不同对手车分别估计参数。
- **换道是瞬间完成的**：现实中的换道需要 3~5 秒，在此期间会同时占用两条车道。

## 8. 思考题

1. 如果自动驾驶车辆不仅看紧邻的前车，还能观测更前方的车辆，对缓解拥堵有帮助吗？

<details><summary>答案</summary>

有帮助。式 (4) 的增益只考虑了紧邻前车。如果提前对前方多辆车的速度做出反应，就不会等扰动在中间被逐级放大之后才被动承受。

</details>

2. 在 260 m 的环道上把车辆从 22 辆减到 12 辆时，即使 $a = 0.6$ 也不会发生拥堵。但此时车速为 12.4 m/s，式 (7) 给出的稳定边界是 1.33 m/s²。这矛盾吗？

<details><summary>答案</summary>

不矛盾。式 (7) 针对的是无限长车队的条件。12 辆车的环道上所能容纳的最长波动，依然属于增益小于 1 的短波扰动，因此会自动衰减。在交互式视图中逐辆增加车辆时，从 14 辆车开始拥堵才会逐渐放大。

</details>

## 参考资料

**论文**

1. M. Treiber, A. Hennecke, D. Helbing, [Congested Traffic States in Empirical Observations and Microscopic Simulations](https://doi.org/10.1103/PhysRevE.62.1805), Physical Review E, 2000（[免费预印本](https://arxiv.org/abs/cond-mat/0002177)）<br>IDM 的奠基论文，并与真实高速公路拥堵数据进行了对比。
2. A. Kesting, M. Treiber, D. Helbing, [General Lane-Changing Model MOBIL for Car-Following Models](https://doi.org/10.3141/1999-10), Transportation Research Record, 2007<br>MOBIL 的原典，包含式 (5) 与式 (6)。
3. R. E. Wilson, J. A. Ward, [Car-Following Models: Fifty Years of Linear Stability Analysis](https://doi.org/10.1080/03081060.2011.530826), Transportation Planning and Technology, 2011<br>系统整理了多种跟驰模型下如式 (7) 的线性稳定性条件。

**扩展阅读**

- Y. Sugiyama 等, [Traffic Jams without Bottlenecks](https://doi.org/10.1088/1367-2630/10/3/033001), New Journal of Physics, 2008：用 22 辆真车制造出无瓶颈幽灵拥堵的经典实验
- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv)：采用 IDM 与 MOBIL 驱动周围车辆的强化学习环境
