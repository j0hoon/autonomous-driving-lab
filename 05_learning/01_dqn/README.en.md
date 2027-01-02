<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# DQN

> **One-line summary**: Predict the future return for each action with a neural network, and choose the action with the highest value.
>
> **Full name**: DQN = Deep Q-Network, a deep neural network that predicts the action value Q
>
> **Abbreviations**: LQR (Linear Quadratic Regulator) · PPO (Proximal Policy Optimization) · SAC (Soft Actor-Critic) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [LQR](../../02_control/04_lqr/README.en.md) · **Run**: `pip install -e ".[learning]"` at the repository root, then `python 05_learning/01_dqn/run.py` (~1 min on 32 cores)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=dqn&lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/05_learning/01_dqn/README.md)

![Small action gap and learning error](../../assets/figures/dqn_gap.svg)

## 1. Intuition

If you can score every move in chess, you simply play the move with the highest score. DQN applies the same idea to driving: it discretizes the steering angle into a finite set of choices and uses a neural network to predict the score of choosing each one.

In chess, a single move can decide the outcome of the game, whereas steering for 0.05 s does not. A slight error can simply be corrected at the next step, so the scores of neighboring actions are nearly identical.

The central question is this: **When actions have nearly identical scores, can the neural network still pick out the best one?**

![Animation example](results/animation.gif)

This shows how training progresses (seed 0). The policy takes a staircase shape, and even after the cost drops, it repeatedly degrades and recovers.

## 2. Problem Definition

- **Input**: Lateral error, heading error, current steering angle
- **Output**: One of $M$ predefined discrete steering angles
- **Assumptions**: Driving on a straight road at 10 m/s, with noiseless state observations

| Symbol | Meaning |
| --- | --- |
| $s_t, a_t, r_t$ | State, action, reward |
| $Q(s, a)$ | Total return obtained by taking $a$ in state $s$ and acting optimally thereafter |
| $\bar{Q}$ | Slowly updated copy of $Q$ (target network) |
| $\gamma$ | Discount factor (0.99) |
| $M$ | Number of actions |
| $G$ | Value gap between the best action and the second-best action |

The reward is the negative of the LQR cost, which allows us to separately compute a near-exact reference value for comparison.

$$
r_t = -(e^2 + \theta_e^2 + 10 \delta_{cmd}^2) \qquad (1)
$$

## 3. Derivation

**Step 1. Break the value into a single step.** The current value equals the immediate reward plus the best value attainable from the next state.

$$
Q(s_t, a_t) = r_t + \gamma \max_a Q(s_{t+1}, a) \qquad (2)
$$

**Step 2. Minimize the error.** Store past experiences in a replay buffer, sample mini-batches randomly, and update the neural network so that both sides of Eq. (2) match. Moving the target simultaneously makes training unstable, so the target is computed using the copy $\bar{Q}$.

**Step 3. Reduce overestimation.** Taking the maximum over noisy estimates tends to select whichever action happens to be overestimated by luck. Let $Q$ choose the action, and let $\bar{Q}$ evaluate its score.

$$
y_t = r_t + \gamma \bar{Q}(s_{t+1}, a^\ast), \qquad a^\ast = \arg\max_a Q(s_{t+1}, a) \qquad (3)
$$

**Step 4. Explore.** Start by choosing actions at random, then gradually anneal the exploration rate down to 5%.

## 4. Analysis and Predictions

**How many actions should we discretize into?** If the values are known accurately, more actions are always better. By approximating each action's score using LQR's value matrix $P$, we can measure the loss caused solely by discretization without any neural network.

**What the neural network must distinguish.** Near the optimum, the loss from steering off by $\Delta$ scales with $\Delta^2$. Finer discretization causes the action gap $G$ to shrink rapidly. Meanwhile, because the neural network tries to fit the full value $Q$, its approximation error scales with the magnitude of the value rather than $G$. Once the error exceeds $G$, the action ranking flips.

> **Predictions**
> 1. When values are known accurately, increasing the number of actions reduces the cost.
> 2. With DQN, on the contrary, performance worsens as the number of actions increases.

## 5. Implementation

This is the part corresponding to Eq. (3) in [dqn.py](dqn.py).

```python
best = q(rows[:, 5:]).argmax(1, keepdim=True)
goal = rows[:, 4:5] + gamma * target(rows[:, 5:]).gather(1, best)
```

Instead of spacing the steering angles uniformly, we cube the normalized grid so that angles near 0 are spaced more densely, since steering angles are small most of the time.

## 6. Experiments

The numbers in this chapter were obtained with PyTorch 1.12.1. Results may vary slightly across versions due to differences in random number generation and operation ordering.

**Conditions**: 200k training steps, 5 seeds, mean cost over 5 s across 200 initial states. LQR's cost is 12.65. Complete tables are in [results/tables.md](results/tables.md).

### 6.1 Discretization Only

| Number of actions | 3 | 5 | 9 | 17 | 33 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Cost with (nearly) exact values | 151.08 | 20.87 | 12.03 | 11.60 | 11.42 |

Prediction 1 holds. With 9 actions, the cost is already lower than LQR. Unlike LQR, which is unaware of the steering rate limit, this method evaluates one step ahead using the actual vehicle model. This difference is examined in detail in [PPO](../02_ppo/README.en.md).

### 6.2 When Values Must Be Learned

![Learning curves](results/learning.png)

Costs are averaged over 5 evaluations during the final 50k steps. Error is the difference between the learned $G$ and the true computed $G$.

| Number of actions | Discount factor | Mean cost | Max cost | $G$ (median) | Error in $G$ (median) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | 0.99 | 23.4 | 51.7 | 0.342 | 0.650 |
| 9 | 0.99 | 31.2 | 87.9 | 0.152 | 0.335 |
| 17 | 0.99 | 41.4 | 171.8 | 0.085 | 0.312 |
| 9 | 0.95 | 26.5 | 72.4 | 0.114 | 0.151 |

Prediction 2 holds. With 9 actions, $G$ is only 1.4% of the value standard deviation (10.7), while the learning error is more than twice as large. Even when the network fits the values well, **it fails to preserve the action ranking.** Increasing to 17 actions leaves the error nearly unchanged while shrinking $G$, pushing the cost even higher.

Training never settles down to the end: a well-performing policy can degrade severalfold by the very next evaluation. Reporting only the final evaluation can look either good or bad purely by chance.

**What we tried to fix it**
- Decaying the learning rate down to 0: did not help.
- Lowering the discount factor to 0.95: halved the error in $G$, but it remained larger than $G$ and the cost still spiked severely.

**Takeaway**: In problems where a single action has little impact, fitting the value accurately and choosing the best action are **two different problems**.

## 7. Limitations

- **Combinatorial explosion with multiple actions**: Discretizing both steering and acceleration into 17 bins each yields 289 actions. Continuous actions are better suited to [PPO](../02_ppo/README.en.md) or [SAC](../03_sac/README.en.md).
- **Approximate reference**: When computing $G$, subsequent steps were assumed to follow an unconstrained LQR controller.
- **DQN fits a different class of problems**: Decisions with only a few discrete actions where each choice has a large impact, such as deciding whether to change lanes. That setting is not tested here.

## 8. Review Questions

1. If the control period is reduced from 0.05 s to 0.01 s, does DQN learn better?

<details><summary>Answer</summary>

It becomes harder. Each action is held for a shorter duration, reducing its effect on the outcome and shrinking $G$. Meanwhile, the magnitude of the value grows with the increased number of steps.

</details>

2. What goes wrong if $\bar{Q}$ is used for both selecting and scoring the action in Eq. (3)?

<details><summary>Answer</summary>

An action whose value happens to be overestimated by noise gets selected, and that inflated value is used directly as the target. Repeating this causes values to be systematically overestimated.

</details>

## References

**Papers**

1. V. Mnih et al., [Human-level Control through Deep Reinforcement Learning](https://doi.org/10.1038/nature14236), Nature, 2015 ([free preprint](https://arxiv.org/abs/1312.5602))<br>The original DQN paper (free link points to the 2013 predecessor paper).
2. H. van Hasselt, A. Guez, D. Silver, [Deep Reinforcement Learning with Double Q-Learning](https://doi.org/10.1609/aaai.v30i1.10295), AAAI, 2016 ([free preprint](https://arxiv.org/abs/1509.06461))<br>Double DQN used in this repository, explaining why Q-values become overestimated.
3. P. Wolf et al., [Learning How to Drive in a Real World Simulation with Deep Q-Networks](https://doi.org/10.1109/IVS.2017.7995727), IEEE Intelligent Vehicles Symposium, 2017<br>Example of learning lane driving with discretized steering angles.

**Further Reading**

- C. Tallec, L. Blier, Y. Ollivier, *Making Deep Q-learning Methods Robust to Time Discretization*, ICML, 2019
