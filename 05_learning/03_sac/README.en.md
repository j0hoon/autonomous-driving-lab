<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# SAC

> **Summary**: Reuse past experience multiple times instead of discarding it, while rewarding the policy for acting with a bit of deliberate randomness.
>
> **Name Origin**: SAC = Soft Actor-Critic, an actor-critic method that also rewards randomness
>
> **Abbreviations**: PPO (Proximal Policy Optimization) · DQN (Deep Q-Network) · LQR (Linear Quadratic Regulator) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [DQN](../01_dqn/README.en.md), [PPO](../02_ppo/README.en.md) · **Run**: From the repository root, run `pip install -e ".[learning]"` then `python 05_learning/03_sac/run.py` (~1 min 30 s on 32 cores)
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=sac&lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/05_learning/03_sac/README.md)

![Experience reuse](../../assets/figures/sac_replay.svg)

## 1. Intuition

Once PPO updates its policy slightly, it discards all the data collected up to that point, because the gradient for the new policy cannot be computed from data collected by the old policy. That is fine in a simulator, but on a real vehicle it is an expensive waste.

Like DQN, SAC learns the value of actions. Because action value does not depend on who took the action, old data can be reused. However, instead of comparing discrete actions one by one, SAC pushes the policy in the direction of higher value to output a continuous steering angle.

The key question is: **if we reuse the same data more times, can we learn with less driving, and at what cost?**

![Animated example](results/animation.gif)

Training progress over time (seed 0). At first the cost actually spikes, but within tens of thousands of steps it approaches LQR.

## 2. Problem Formulation

- **Inputs**: lateral error, heading error, current steering angle
- **Outputs**: steering angle command
- **Assumptions**: driving on a straight road at 10 m/s, with noiseless state observations. The reward is the same as Eq. (1) in [PPO](../02_ppo/README.en.md)

| Symbol | Meaning |
| --- | --- |
| $\pi(a \mid s)$ | Policy: sampled from a normal distribution and mapped into $[-1, 1]$ via tanh |
| $Q_1, Q_2$ | Two action-value functions trained separately |
| $\bar{Q}_1, \bar{Q}_2$ | Slowly tracking target copies |
| $\alpha$ | Weight of the reward given for randomness |
| $n$ | Number of new samples collected per update |
| $B$ | Number of samples used per update (256) |

## 3. Derivation

**Step 1. Reward randomness as well.** When probability concentrates on a single action, $-\log\pi$ becomes small. Adding this term to the reward encourages trying multiple actions when uncertain.

$$
J = E\left[\sum_t \gamma^t (r_t - \alpha \log \pi(a_t \mid s_t))\right] \qquad (1)
$$

**Step 2. Learn the value.** Replace the maximum in the DQN target with an action $a'$ sampled from the policy. To prevent overestimation, take the smaller of the two value estimates.

$$
y_t = r_t + \gamma \left(\min_i \bar{Q}_i(s_{t+1}, a') - \alpha \log \pi(a' \mid s_{t+1})\right) \qquad (2)
$$

**Step 3. Push the policy.** Update the policy toward actions with both higher value and higher randomness.

$$
\min_\pi E\left[\alpha \log \pi(a \mid s) - \min_i Q_i(s, a)\right] \qquad (3)
$$

**Step 4. Automatically tune randomness.** If the policy's randomness is larger than the target, decrease $\alpha$; if it is smaller, increase $\alpha$.

## 4. Analysis and Predictions

If $n$ new samples are collected and $B$ samples are drawn for each update, the average number of times each sample is used is

$$
\text{Reuse} = \frac{B}{n} \qquad (4)
$$

If learning depends primarily on the number of updates, the amount of driving required is proportional to $n$. Reducing $n$ from 16 to 1 reduces driving to 1/16.

> **Predictions**
> 1. The driving required to reach target performance decreases proportionally to $n$.
> 2. Reducing $n$ too much leaves insufficient data and degrades final performance.

## 5. Implementation

This is the part of [sac.py](sac.py) corresponding to Eq. (2).

```python
next_action, next_log_prob = sample(actor, later)
goal = gain + gamma * (lowest(targets, later, next_action) - alpha * next_log_prob)
```

Passing an action through tanh stretches and compresses its probability density, which must be corrected. The `squash` term in `sample` performs this correction. Without it, the policy mistakenly believes it still has high randomness even when pinned against the steering limits.

## 6. Experiments

The numbers in this chapter were obtained with PyTorch 1.12.1. Results may vary slightly across versions due to differences in random number generation and operation order.

**Setup**: All runs perform the same 6,000 updates, varying only $n$. 5 seeds. The target cost is 15, and LQR achieves 12.65. The full tables are in [results/tables.md](results/tables.md).

![Reuse](results/reuse.png)

| $n$ | Reuse per sample | Total driving steps | Steps to target (median) | Final cost |
| ---: | ---: | ---: | ---: | ---: |
| 16 | 16 | 96000 | 40000 | 14.6 ± 0.7 |
| 4 | 64 | 24000 | 11000 | 14.4 ± 1.6 |
| 1 | 256 | 6000 | 4750 | 13.9 ± 1.2 |

Prediction 1 mostly holds. When $n$ dropped to 1/16, the required driving dropped to about 1/8. One reason it is not strictly proportional is that the first 2,000 steps only collect data without any updates. 4,750 steps correspond to **about 4 minutes** of real driving.

**Prediction 2 was wrong.** Even using only 1/16 as much data, the final cost did not get worse. With only 3 state variables, 6,000 steps appear sufficient to cover the state space. That does not mean the same holds for more complex problems.

### Comparison with PPO

| Method | Steps to cost 15 (median) | Cost after training |
| --- | ---: | ---: |
| PPO | ~41000 | **11.66 ± 0.05** |
| SAC ($n = 1$) | **4750** | 13.9 ± 1.2 |

SAC requires far less driving, but its final precision is rougher: its cost is higher than LQR and varies across seeds. Even in a separate test extended to 200,000 steps, the final cost ranged from 12.4 to 16.5, and lowering the learning rate did not help. As with DQN, this may be because the neural network cannot distinguish small differences in value, though this was not verified.

**Takeaway**: Use SAC when samples are expensive, and PPO when compute is cheap and samples are free. **Sample efficiency and final precision are different properties.**

## 7. Limitations

- **Compute does not decrease**: Driving decreases, but the number of updates stays the same.
- **Minimal tuning**: Only one network size and learning rate were tested. With careful tuning, the gap relative to PPO could change.
- **Dangerous during training**: Driving less does not mean driving safely. Early policies veer off the road.

## 8. Check Your Understanding

1. Why can't PPO also reuse the same data hundreds of times?

<details><summary>Answer</summary>

It cannot. PPO's gradient is only valid near the policy that collected the data. After several updates, the policy drifts away, the probability ratio gets clipped, and there is nothing left to learn. In contrast, SAC's value function can be learned regardless of which policy collected the data.

</details>

2. Should actions also be sampled randomly from the policy during evaluation?

<details><summary>Answer</summary>

No. Randomness is for learning. Here as well, the mean of the distribution was used during evaluation.

</details>

## References

**Papers**

1. T. Haarnoja, A. Zhou, P. Abbeel, S. Levine, [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor](https://proceedings.mlr.press/v80/haarnoja18b.html), ICML, 2018 ([Preprint](https://arxiv.org/abs/1801.01290))<br>The original SAC paper introducing the entropy-regularized objective that rewards randomness.
2. T. Haarnoja et al., [Soft Actor-Critic Algorithms and Applications](https://arxiv.org/abs/1812.05905), arXiv, 2018<br>Derivation of the automatic temperature tuning used in this repository.
3. T. Haarnoja, S. Ha, A. Zhou, J. Tan, G. Tucker, S. Levine, [Learning to Walk via Deep Reinforcement Learning](https://arxiv.org/abs/1812.11103), RSS, 2019<br>An example applying automatic temperature tuning to learning on a real robot.
