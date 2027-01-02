<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# DQN: CARLA Experiments

> **One-line summary**: With exact action values, even 9 discrete steering angles drive as well as LQR on CARLA straight roads. In curves, the car drifts out by 31 cm (and leaves the lane with 5 angles), while providing the curve feedforward externally drops error to 3 cm. Learned DQN costs 1.5–2× as much and varies widely across seeds.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · DQN (Deep Q-Network) · PPO (Proximal Policy Optimization) · LQR (Linear Quadratic Regulator) · RMS (Root Mean Square)
>
> **Original document**: [DQN](../../../05_learning/01_dqn/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/05_learning/01_dqn/run.py --port 2000` (~15 min). Use `--replot` without a server. Policies are already saved; to retrain, run `python 08_carla/05_learning/learn.py dqn` in a PyTorch environment

![CARLA view](results/carla.gif)

The same 9-action DQN policy taking the first city curve (Town10HD) at 10 m/s. Left: as learned; right: with the curve's required steering and slip angle added externally. Recorded with [film_bend.py](../film_bend.py).

## 1. What to Verify

DQN discretizes steering into a handful of angles and picks one. On straight roads, 0° is optimal most of the time, so coarse actions still cope. In a curve, the car must **continuously** hold an angle around 4°.

| Original conclusion | Original experiment value (cost; LQR 12.65) | Why it may differ in CARLA |
| --- | --- | --- |
| With exact Q-values, finer discretization is always better | 5 actions: 20.87, 9: 12.03, 17: 11.60 | In curves, the needed angle falls between discrete actions |
| Learned DQN gets worse with more actions | 5: 23.4, 9: 31.2, 17: 41.4 | Faster steering actuators make each discrete choice hit harder |

## 2. Test Conditions

- **Steering actions**: Denser near 0°, symmetric left and right, as in the original:
  - **5 actions**: 0, 4.4, 35.0°
  - **9 actions**: 0, 0.5, 4.4, 14.8, 35.0°
  - **17 actions**: 0, 0.1, 0.5, 1.8, 4.4, 8.5, 14.8, 23.4, 35.0°
- **Policies**:
  - **DQN**: Trained with the original `dqn.py` unchanged for 200k steps on both the original vehicle and the [CARLA vehicle model](../../00_vehicle_measurement/README.en.md). 5 seeds, final policy
  - **Exact Q-value**: As in Section 6.1 of the original document, rolls each steering angle forward one step in the model and evaluates the remainder with LQR's value function. No learning
  - **LQR**: Same cost function, continuous steering
- **Straight and curve**: Identical to [PPO's experiment](../02_ppo/README.en.md#2-test-conditions). Straight is the 5 s cost over 10 initial states; curve is the first city curve (radius 40 m entry, 51 m exit) at 10 m/s. Curve feedforward is also applied identically
- **Difference from the original**: Original tables averaged the last five evaluations; here we report the cost of the single final policy actually driven

## 3. Predictions

The curve requires $\arctan(L/R)$, i.e., 4.3° at entry and 3.4° toward the exit. The closest discrete angle is 4.4°, barely enough to hold the entry with almost no margin to pull back after drifting. The next larger action is 14.8° (9 actions) or 35° (5 actions). Supplying curve feedforward adds the required angle externally so the policy only chooses near 0°.

Precomputed on the CARLA vehicle model:

| CARLA vehicle model | Straight cost | Curve [cm], as-is | Curve with feedforward |
| --- | ---: | ---: | ---: |
| LQR | 10.8 | 22.0 | 1.5 |
| Exact Q, 5 actions | 12.7 | 79.0 | 6.7 |
| Exact Q, 9 actions | 10.8 | 28.0 | 3.5 |
| Exact Q, 17 actions | 10.3 | 23.9 | 1.6 |
| DQN, 9 actions | 21.4 ± 9.7 | 37.2 ± 17.4 | 24.0 ± 20.6 |

> **Predictions**
> 1. With exact Q-values, 9 actions suffice on straight roads.
> 2. In curves, coarser discretization drifts further out; 5 actions may even leave the lane.
> 3. Supplying curve feedforward nearly eliminates the gap between coarse and fine actions.
> 4. As in the original, learned DQN performs worst with 17 actions.

## 4. Results

![Number of steering actions](results/coarse.png)

Left and center: steering commands entering the city curve; right: cost on CARLA straight roads (one dot per seed). Table DQN rows are trained on the CARLA vehicle model; full results including policies trained on the original vehicle are in [results/tables.md](results/tables.md).

| CARLA | Straight cost | Curve [cm], as-is | Curve with feedforward | Command rate, with ff [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| LQR | 11.2 | 22.1 | 1.5 | 3 |
| Exact Q, 5 actions | 12.7 | **91.6** | 5.7 | 17 |
| Exact Q, 9 actions | 11.2 | 30.8 | 3.3 | 9 |
| Exact Q, 17 actions | 10.6 | 23.1 | 1.6 | 4 |
| DQN, 5 actions | 20.3 ± 7.2 | 60.2 ± 14.4 | 23.8 ± 12.5 | 20 ± 4 |
| DQN, 9 actions | 21.7 ± 9.7 | 38.6 ± 18.0 | 23.9 ± 20.5 | 42 ± 49 |
| DQN, 17 actions | 16.3 ± 4.5 | 33.0 ± 14.8 | 19.1 ± 8.7 | 36 ± 25 |

Predictions 1–3 hold. Even with exact Q-values, 5 actions exited the lane in the curve (max 2.3 m), dropping to 6 cm with curve feedforward. That run differs from the model (79.0 cm) by 12.6 cm because a tiny state difference flips which discrete angle gets selected, amplifying small discrepancies.

**Prediction 4 failed.** For DQN trained on the CARLA model, 17 actions actually has the lowest mean cost. For DQN trained on the original vehicle, 17 actions has the highest mean (45.7), yet that is driven by a single outlier seed (162) while the other four lie between 14.0 and 19.4. Variance is too large for 5 seeds to rank action counts.

## 5. Why It Changed

### Coarse Discretization Can Be Compensated Externally

With exact Q-values and 5 actions, the car held 4.4° nearly the entire curve. Almost equal to the 4.3° needed at entry, it had no surplus to recover once pushed outward, reaching 2.3 m. The next angle (35°) carries too high a control cost to pick. With 9 actions, the policy briefly tapped 14.8° twice (left plot) and stopped the drift at 0.7 m.

Adding curve feedforward shifts the action grid around the required steering angle so its densest region sits right where needed. **Shifting the center** helps far more than subdividing further: 33 actions without feedforward still give 22.6 cm, whereas 9 actions with feedforward give 3.3 cm.

### The Remaining Gap Comes from Learning Error

For the same 9 actions, exact Q-values achieve 3.3 cm while learned DQN gives 23.9 ± 20.5 cm. Approximation error in the learned Q-values—not coarse discretization—drives most of the error. Some seeds still pick 0° dozens of centimeters off center; the worst seed already ran 61 cm off center on the straight before entering the curve.

This matches the original document's explanation: when value differences between neighboring actions are smaller than function-approximation error, the network cannot distinguish them. However, value gaps and approximation errors were not measured separately on this vehicle.

## 6. Limitations

- **Only 5 seeds**: This experiment cannot establish a statistically reliable ranking among 5, 9, and 17 actions for DQN.
- **Only the final policy was driven**: As shown in the original document, DQN fluctuates wildly between evaluations; picking the best checkpoint during training could improve results.
- **Exact Q is still an approximation**: It assumes unconstrained LQR from the next step onward.
- **Single radius and speed**: If the required steering angle happens to align with one of the discrete actions, drift shrinks fortuitously.
