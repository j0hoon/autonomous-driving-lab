<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PPO

> **一句话总结**：提高已尝试动作中表现优于平均水平者的概率，但每次只做小幅调整。
>
> **名称解析**：PPO = Proximal Policy Optimization，每次仅小幅更新策略的近端策略优化
>
> **缩写说明**：LQR（Linear Quadratic Regulator，线性二次调节器） · MPC（Model Predictive Control，模型预测控制） · QP（Quadratic Programming，二次规划） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[LQR](../../02_control/04_lqr/README.zh.md)、[MPC](../../02_control/05_mpc/README.zh.md)、[DQN](../01_dqn/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e ".[learning]"` 后运行 `python 05_learning/02_ppo/run.py`（32 核下约 1 分 30 秒）
>
> **在线体验**：[在浏览器中调整参数的交互式演示](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=ppo&lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/05_learning/02_ppo/README.md)

![概率比裁剪](../../assets/figures/ppo_clip.svg)

## 1. 直观理解

LQR 已知车辆模型，通过求解方程得到答案。强化学习则在不知模型的情况下亲自驾驶，并更频繁地选择代价更低的动作。

强化学习的结果很难判断是否足够好。当分数不再上升时，无法分辨它已经达到最优，还是学习陷入了停滞。因此这里直接把 LQR 的代价作为奖励，从而有了可以对比的基准。

核心问题是：**不知道模型的 PPO，能否追上知道模型的 LQR？**

![动态示例](results/animation.gif)

这是训练推进的过程（随机种子 0）。在路径附近，它与 LQR 的直线轨迹重合；在远离路径处，转向会更加谨慎。

## 2. 问题定义

- **输入**：横向误差、航向角误差、当前转向角
- **输出**：转向角指令
- **假设**：以 10 m/s 沿直道行驶，且无噪声地获取状态

| 符号 | 含义 |
| --- | --- |
| $s_t, a_t, r_t$ | 状态、动作、奖励 |
| $\pi_\phi(a \mid s)$ | 策略：在给定状态下采样动作的正态分布 |
| $V(s)$ | 状态价值：未来将获得的奖励之和 |
| $A_t$ | 优势：该动作比平均水平好多少 |
| $\gamma, \lambda$ | 折扣因子（0.99），优势估计的衰减系数（0.95） |
| $\epsilon$ | 限制策略更新幅度的阈值（0.2） |

奖励取 LQR 代价的相反数。

$$
r_t = -(e^2 + \theta_e^2 + 10 \delta_{cmd}^2) \qquad (1)
$$

## 3. 公式推导

**第 1 步：提高好动作的概率。** 对期望奖励 $J$ 关于策略参数求导，得到概率对数的梯度乘以优势后的期望。

$$
\nabla J = E[A_t \nabla \log \pi_\phi(a_t \mid s_t)] \qquad (2)
$$

**第 2 步：估计优势。** 计算单步之后价值给出的预期差值 $d_t$，并将越远的未来以越小的权重累加起来。

$$
d_t = r_t + \gamma V(s_{t+1}) - V(s_t), \qquad A_t = \sum_k (\gamma\lambda)^k d_{t+k} \qquad (3)
$$

**第 3 步：不要改变太多。** 式 (2) 仅在采集数据的旧策略附近才成立。当新策略与旧策略的概率比 $\rho_t$ 超出 $1 \pm \epsilon$ 时，将其裁剪，使继续偏离不再带来额外收益。

$$
L = E[\min(\rho_t A_t, \text{clip}(\rho_t, 1 - \epsilon, 1 + \epsilon) A_t)] \qquad (4)
$$

## 4. 分析与预测

若车辆是线性的且未触发限制，则 LQR 为最优解。此时总代价与初始误差的平方成正比，因此把初始误差缩小为原来的 $c$ 倍并将代价除以 $c^2$ 后，数值应当保持一致。

> **预测**
> 1. 由于 LQR 是最优的，PPO 只能逼近 LQR，而无法超越它。

## 5. 代码实现

以下是 [ppo.py](ppo.py) 中对应式 (4) 的部分。

```python
ratio = (dist.log_prob(actions[pick]) - log_probs[pick]).exp()
gain = torch.min(ratio * advantages[pick], ratio.clamp(1.0 - clip, 1.0 + clip) * advantages[pick])
```

经过 5 秒后截断行驶并不是失败。因此即使在截断那一刻，也要保留式 (3) 中的 $V(s_{t+1})$，只切断其后的累加项。如果把该价值设为 0，策略就会错误地学到“只要时间一到，代价就会消失”。

## 6. 实验

本章的数值在 PyTorch 1.12.1 下测得。由于随机数与运算顺序不同，在其他版本中结果会略有差异。

**条件**：训练 20 万步，5 个随机种子，在 200 个初始状态下统计 5 秒内的平均代价。训练始终在倍率 1 下进行。完整表格见 [results/tables.md](results/tables.md)。

![学习曲线](results/learning.png)

| 转向速率限制 | 初始误差倍率 | LQR | MPC | PPO | 胜过 LQR 的种子数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 有（60 deg/s） | 1 | 12.65 | **11.48** | 11.66 ± 0.05 | 5/5 |
| 有（60 deg/s） | 0.1 | 10.66 | 10.66 | 11.33 ± 1.00 | 0/5 |
| 无 | 1 | 10.63 | 10.63 | 10.96 ± 0.20 | 0/5 |
| 无 | 0.1 | 10.66 | 10.66 | 17.02 ± 4.47 | 0/5 |

**预测 1 是错的。** 在最初的实验中，PPO 取得了比 LQR 低 8% 的代价。我们怀疑这是因为该车辆存在转向速率限制而 LQR 对此一无所知，于是去掉限制重新训练。结果 5 个随机种子全部由 LQR 胜出。当误差很小、几乎不会触发限制时也是如此。

那么知道这一限制的控制器表现如何呢？我们为 [MPC](../../02_control/05_mpc/README.zh.md) 设置了相同的代价，并把转向速率限制写入约束。MPC 在所有条件下的代价都低于 PPO 的全部 5 个种子。PPO 跑了 20 万步才学到的东西，MPC 只需一行约束就能得到。

PPO 的弱点也暴露了出来。在误差较小的区域，代价差异同样很小，因此难以学好。在无限制车辆的 0.1 倍率下，其代价平均比 LQR 高出 60%，且不同种子之间波动很大。

**总结**：PPO 胜过 LQR 并非因为它更聪明，而是**因为它亲身经历了 LQR 模型中所没有的限制**。只要是能够写进模型里的信息，直接使用模型往往更好。

## 7. 局限性

- **需要大量数据**：20 万步相当于实际驾驶 2.8 小时。LQR 无需实际行驶即可求得答案。
- **这是一个有利于 MPC 的问题**：车辆模型精确且道路为直线。在难以建立模型的问题中，胜负顺序可能会改变。
- **运行时 PPO 更轻量**：PPO 只需对一个小神经网络做一次前向计算，而 MPC 每一步都要求解一个 QP。
- **缺乏安全保证**：在训练中未曾见过的状态下，无法预知它会做出什么行为。

## 8. 思考题

1. 当看到“强化学习击败了传统控制器”的结果时，首先应该问什么？

<details><summary>答案</summary>

应该先问传统控制器的假设在该环境中是否成立。在这里，仅仅去掉一个限制，胜负就发生了逆转。

</details>

## 参考资料

**论文**

1. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov, [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347), arXiv, 2017<br>提出裁剪概率比目标函数的原始论文。
2. J. Schulman, P. Moritz, S. Levine, M. Jordan, P. Abbeel, [High-Dimensional Continuous Control Using Generalized Advantage Estimation](https://arxiv.org/abs/1506.02438), ICLR, 2016<br>阐述在估计优势时 $\lambda$ 如何权衡偏差与方差。
3. L. Engstrom et al., [Implementation Matters in Deep Policy Gradients: A Case Study on PPO and TRPO](https://arxiv.org/abs/2005.12729), ICLR, 2020<br>分析表明性能在很大程度上取决于实现细节。
