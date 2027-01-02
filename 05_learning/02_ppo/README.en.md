<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PPO

> **One-line summary**: Increase the probability of actions that performed better than average among those tried, while changing the policy only a little at a time.
>
> **Full name**: PPO = Proximal Policy Optimization
>
> **Abbreviations**: LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · QP (Quadratic Programming) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [LQR](../../02_control/04_lqr/README.en.md), [MPC](../../02_control/05_mpc/README.en.md), [DQN](../01_dqn/README.en.md) · **Run**: `pip install -e ".[learning]"` at the repository root, then `python 05_learning/02_ppo/run.py` (about 1 min 30 s on 32 cores)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=ppo&lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/05_learning/02_ppo/README.md)

![Probability ratio clipping](../../assets/figures/ppo_clip.svg)

## 1. Intuition

LQR knows the vehicle model and solves equations to find the answer. Reinforcement learning drives without knowing the model, and repeats actions that yielded lower cost more often.

It is hard to judge whether a reinforcement learning result is good. When the score stops improving, you cannot tell whether it is optimal or learning has stalled. So here we use LQR's cost directly as the reward, giving us a benchmark to compare against.

The core question is this: **Can PPO, which does not know the model, catch up with LQR, which does?**

![Animation example](results/animation.gif)

Training in progress (seed 0). Near the path it overlaps with LQR's straight trajectory, and farther away it steers more cautiously.

## 2. Problem Definition

- **Input**: Lateral error, heading error, current steering angle
- **Output**: Steering angle command
- **Assumptions**: Driving on a straight road at 10 m/s, with noise-free state observations

| Symbol | Meaning |
| --- | --- |
| $s_t, a_t, r_t$ | State, action, reward |
| $\pi_\phi(a \mid s)$ | Policy: normal distribution from which actions are sampled given the state |
| $V(s)$ | State value: sum of future rewards |
| $A_t$ | Advantage: how much better that action was than the average |
| $\gamma, \lambda$ | Discount factor (0.99), decay for advantage estimation (0.95) |
| $\epsilon$ | Limit on how much the policy can change (0.2) |

The reward is the negative of the LQR cost.

$$
r_t = -(e^2 + \theta_e^2 + 10 \delta_{cmd}^2) \qquad (1)
$$

## 3. Derivation

**Step 1. Increase the probability of good actions.** Differentiating the expected reward $J$ with respect to the policy parameters yields the average of the log-probability gradient multiplied by the advantage.

$$
\nabla J = E[A_t \nabla \log \pi_\phi(a_t \mid s_t)] \qquad (2)
$$

**Step 2. Estimate the advantage.** Compute the difference $d_t$ from the expectation calculated using the value one step ahead, and sum future terms with smaller weights the farther ahead they are.

$$
d_t = r_t + \gamma V(s_{t+1}) - V(s_t), \qquad A_t = \sum_k (\gamma\lambda)^k d_{t+k} \qquad (3)
$$

**Step 3. Do not change too much.** Eq. (2) holds only near the policy that collected the data. When the probability ratio $\rho_t$ between the new and old policies goes outside $1 \pm \epsilon$, clip it so there is no further gain.

$$
L = E[\min(\rho_t A_t, \text{clip}(\rho_t, 1 - \epsilon, 1 + \epsilon) A_t)] \qquad (4)
$$

## 4. Analysis and Predictions

If the vehicle is linear and hits no limits, LQR is optimal. In that case the cost is proportional to the square of the initial error, so scaling the initial error by $c$ and dividing the cost by $c^2$ should leave the value unchanged.

> **Prediction**
> 1. Because LQR is optimal, PPO can only approach LQR without surpassing it.

## 5. Implementation

This is the part in [ppo.py](ppo.py) corresponding to Eq. (4).

```python
ratio = (dist.log_prob(actions[pick]) - log_probs[pick]).exp()
gain = torch.min(ratio * advantages[pick], ratio.clamp(1.0 - clip, 1.0 + clip) * advantages[pick])
```

Ending a rollout after 5 seconds is not a failure. Therefore, even at the moment of truncation, $V(s_{t+1})$ in Eq. (3) is kept, and only the sum beyond it is cut off. Setting the value to 0 would make the policy mistakenly learn that cost disappears once time runs out.

## 6. Experiments

The numbers in this chapter were obtained with PyTorch 1.12.1. Due to differences in random numbers and operation ordering, other versions may produce slightly different results.

**Setup**: 200k training steps, 5 seeds, average cost over 5 seconds across 200 initial states. Training was always conducted at scale 1. Full tables are in [results/tables.md](results/tables.md).

![Learning curves](results/learning.png)

| Steering rate limit | Initial error scale | LQR | MPC | PPO | Seeds beating LQR |
| --- | ---: | ---: | ---: | ---: | ---: |
| Yes (60 deg/s) | 1 | 12.65 | **11.48** | 11.66 ± 0.05 | 5/5 |
| Yes (60 deg/s) | 0.1 | 10.66 | 10.66 | 11.33 ± 1.00 | 0/5 |
| No | 1 | 10.63 | 10.63 | 10.96 ± 0.20 | 0/5 |
| No | 0.1 | 10.66 | 10.66 | 17.02 ± 4.47 | 0/5 |

**Prediction 1 was wrong.** In the first experiment, PPO achieved an 8% lower cost than LQR. Suspecting that this vehicle has a steering rate limit that LQR does not know about, we removed the limit and retrained. Then LQR won on all five seeds. The same holds when the error is small so the limit is rarely hit.

Then what about a controller that knows the limit? We gave [MPC](../../02_control/05_mpc/README.en.md) the same cost and added the steering rate limit as a constraint. MPC achieved lower cost than all five PPO seeds across every condition. What PPO learned by running 200k steps, MPC obtains with a single line of constraint.

PPO's weakness is also visible. Where errors are small, differences in cost are small as well, making it hard to learn well. On the unconstrained vehicle at scale 0.1, the cost is on average 60% higher than LQR and varies widely across seeds.

**Takeaway**: PPO beat LQR not because it is smarter, but **because it experienced a limit missing from LQR's model**. Whatever can be put into the model is better used directly.

## 7. Limitations

- **Data hungry**: 200k steps correspond to 2.8 hours of real driving. LQR computes the answer without driving.
- **A problem favorable to MPC**: The vehicle model is exact and the road is straight. On problems where modeling is difficult, the ranking can change.
- **PPO is lightweight at runtime**: PPO only evaluates a small neural network once, whereas MPC solves a QP at every step.
- **No guarantees**: There is no telling what it will do in states unseen during training.

## 8. Review Questions

1. When you see a result claiming reinforcement learning beat a classical controller, what should you ask first?

<details><summary>Answer</summary>

You should ask whether the classical controller's assumptions held in that environment. Here too, removing a single limit reversed the winner.

</details>

## References

**Papers**

1. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov, [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347), arXiv, 2017<br>The original paper introducing the clipped probability ratio objective.
2. J. Schulman, P. Moritz, S. Levine, M. Jordan, P. Abbeel, [High-Dimensional Continuous Control Using Generalized Advantage Estimation](https://arxiv.org/abs/1506.02438), ICLR, 2016<br>How $\lambda$ trades off bias and variance when estimating advantages.
3. L. Engstrom et al., [Implementation Matters in Deep Policy Gradients: A Case Study on PPO and TRPO](https://arxiv.org/abs/2005.12729), ICLR, 2020<br>Analysis showing that performance depends heavily on implementation details.
