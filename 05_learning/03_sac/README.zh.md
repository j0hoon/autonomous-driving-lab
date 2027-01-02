<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# SAC

> **一句话总结**：不丢弃过去的经验而是多次复用，同时对保持一定随机性的动作给予奖励。
>
> **名称由来**：SAC = Soft Actor-Critic，同时奖励随机性的演员-评论家（Actor-Critic）算法
>
> **缩写**：PPO（Proximal Policy Optimization，近端策略优化） · DQN（Deep Q-Network，深度 Q 网络） · LQR（Linear Quadratic Regulator，线性二次调节器） · CARLA（Car Learning to Act，自动驾驶模拟器）
>
> **前置阅读**：[DQN](../01_dqn/README.zh.md)、[PPO](../02_ppo/README.zh.md) · **运行**：在仓库根目录执行 `pip install -e ".[learning]"` 后运行 `python 05_learning/03_sac/run.py`（32 核下约 1 分 30 秒）
>
> **亲自体验**：[可在浏览器中调参的交互式视图](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=sac&lang=zh)
>
> **CARLA 实验**：[在 CARLA 的城市和车辆上重做同样的实验（韩语）](../../08_carla/05_learning/03_sac/README.md)

![经验复用](../../assets/figures/sac_replay.svg)

## 1. 直观理解

PPO 只要稍微更新一下策略，就会丢掉此前收集的所有数据，因为无法用旧策略收集的数据来计算新策略的梯度。这在仿真器里无所谓，但在实车上却是昂贵的浪费。

SAC 像 DQN 一样学习动作的价值。由于价值与是谁做出了该动作无关，因此旧数据也可以继续使用。不过它不是逐个比较离散动作，而是把策略推向价值更高的方向，从而输出连续的转向角。

核心问题是：**把同一份数据复用更多次，能否用更少的行驶里程学会控制？代价又是什么？**

![动态示例](results/animation.gif)

训练过程示意图（随机种子 0）。起初代价反而会飙升，但几万步之内就会逼近 LQR。

## 2. 问题定义

- **输入**：横向误差、航向误差、当前转向角
- **输出**：转向角指令
- **假设**：以 10 m/s 在直线道路上行驶，且状态观测无噪声。奖励函数与 [PPO](../02_ppo/README.zh.md) 的式 (1) 相同

| 符号 | 含义 |
| --- | --- |
| $\pi(a \mid s)$ | 策略：从正态分布中采样后通过 tanh 映射到 $[-1, 1]$ |
| $Q_1, Q_2$ | 分别学习的两个价值函数 |
| $\bar{Q}_1, \bar{Q}_2$ | 缓慢跟踪的目标网络副本 |
| $\alpha$ | 给予随机性奖励的权重系数 |
| $n$ | 每次更新新采集的样本数 |
| $B$ | 每次更新使用的样本数（256） |

## 3. 公式推导

**第 1 步：也对随机性给予奖励。** 当概率集中在某一个动作上时， $-\log\pi$ 会变小。将该项加入奖励后，不确定时就会尝试多种动作。

$$
J = E\left[\sum_t \gamma^t (r_t - \alpha \log \pi(a_t \mid s_t))\right] \qquad (1)
$$

**第 2 步：学习价值。** 将 DQN 目标中的最大值替换为由策略采样的动作 $a'$。为避免高估，取两个价值估计中的较小者。

$$
y_t = r_t + \gamma \left(\min_i \bar{Q}_i(s_{t+1}, a') - \alpha \log \pi(a' \mid s_{t+1})\right) \qquad (2)
$$

**第 3 步：推动策略更新。** 朝着价值更大且随机性更高的方向调整策略。

$$
\min_\pi E\left[\alpha \log \pi(a \mid s) - \min_i Q_i(s, a)\right] \qquad (3)
$$

**第 4 步：自动调节随机性。** 如果策略的随机性高于目标值，就减小 $\alpha$；如果低于目标值，就增大 $\alpha$。

## 4. 分析与预测

如果每次更新采集 $n$ 个新样本并取出 $B$ 个样本来训练，那么单个样本平均被使用的次数为

$$
\text{复用次数} = \frac{B}{n} \qquad (4)
$$

如果学习所需的是更新次数，那么所需的行驶步数就与 $n$ 成正比。将 $n$ 从 16 降到 1，行驶步数就会降为原来的 1/16。

> **预测**
> 1. 达到目标性能所需的行驶步数会随 $n$ 成比例减少。
> 2. 降得过低会导致数据不足，使最终性能变差。

## 5. 实现

这是 [sac.py](sac.py) 中对应式 (2) 的部分。

```python
next_action, next_log_prob = sample(actor, later)
goal = gain + gamma * (lowest(targets, later, next_action) - alpha * next_log_prob)
```

动作经过 tanh 变换后，其概率密度会随压缩与拉伸而变化，必须进行修正。`sample` 中的 `squash` 就是这一修正项。如果漏掉它，即使策略已经贴紧转向极限，也会误以为自己仍然具有很高的随机性。

## 6. 实验

本章数据均在 PyTorch 1.12.1 下测得。由于随机数生成和运算顺序不同，其他版本的结果可能会有细微差异。

**条件**：所有实验的更新次数均固定为 6000 次，只改变 $n$。共 5 个随机种子。目标代价为 15，LQR 为 12.65。完整表格见 [results/tables.md](results/tables.md)。

![复用效果](results/reuse.png)

| $n$ | 每样本复用次数 | 总行驶步数 | 达到目标的步数（中位数） | 最终代价 |
| ---: | ---: | ---: | ---: | ---: |
| 16 | 16 | 96000 | 40000 | 14.6 ± 0.7 |
| 4 | 64 | 24000 | 11000 | 14.4 ± 1.6 |
| 1 | 256 | 6000 | 4750 | 13.9 ± 1.2 |

预测 1 基本成立。 $n$ 降为 1/16 后，所需行驶步数降为大约 1/8。没有严格成比例的原因之一是，前 2000 步只采集数据而不进行更新。4750 步折合实际驾驶时间**约 4 分钟**。

**预测 2 错了。** 即使只使用了 1/16 的数据，最终代价也并没有变差。由于状态只有 3 维，6000 步似乎已经足够覆盖状态空间。但这并不意味着在更复杂的问题上也是如此。

### 与 PPO 对比

| 方法 | 达到代价 15 的步数（中位数） | 训练结束后的代价 |
| --- | ---: | ---: |
| PPO | 约 41000 | **11.66 ± 0.05** |
| SAC ($n = 1$) | **4750** | 13.9 ± 1.2 |

SAC 所需的行驶步数少得多，但收尾精度较粗糙：代价高于 LQR，且不同随机种子间差异较大。在额外延长到 20 万步的测试中，最终代价仍在 12.4~16.5 之间，降低学习率也没有改善。这可能像 DQN 一样，是因为神经网络难以分辨微小的价值差异，但这一点尚未经过验证。

**小结**：样本代价高时选 SAC，算力廉价且样本免费时选 PPO。**样本效率与最终精度是两种不同的性质。**

## 7. 局限性

- **计算量不会减少**：行驶步数减少了，但更新次数并没有变。
- **几乎没有调参**：神经网络规模和学习率只用了一组固定值。经过充分调参后，与 PPO 的差距可能会发生变化。
- **训练过程中存在危险**：跑得少不代表开得安全。训练初期的策略会偏离道路。

## 8. 思考题

1. 在 PPO 中不能也把同一批数据重复使用几百次吗？

<details><summary>答案</summary>

不能。PPO 的梯度只在采集数据的策略附近才准确。多次更新后策略会偏离，概率比被裁剪，也就无法继续学到有效信息。而 SAC 的价值函数则与采集数据的策略无关，可以持续学习。

</details>

2. 评估时也需要从策略中随机采样动作吗？

<details><summary>答案</summary>

不需要。随机性是为了学习而引入的。本文中评估时使用的也是分布的均值。

</details>

## 参考资料

**论文**

1. T. Haarnoja, A. Zhou, P. Abbeel, S. Levine, [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor](https://proceedings.mlr.press/v80/haarnoja18b.html), ICML, 2018 ([免费公开版](https://arxiv.org/abs/1801.01290))<br>提出奖励随机性的目标函数与 SAC 算法的原始论文。
2. T. Haarnoja et al., [Soft Actor-Critic Algorithms and Applications](https://arxiv.org/abs/1812.05905), arXiv, 2018<br>本仓库采用的自动温度调节机制的推导。
3. T. Haarnoja, S. Ha, A. Zhou, J. Tan, G. Tucker, S. Levine, [Learning to Walk via Deep Reinforcement Learning](https://arxiv.org/abs/1812.11103), RSS, 2019<br>将自动温度调节用于真实机器人学习的实例。
