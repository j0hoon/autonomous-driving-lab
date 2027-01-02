<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# SAC: CARLA Experiments

> **One-line summary**: SAC trained on just 5 minutes of driving (6000 steps) drives in CARLA just as well as SAC trained on 80 minutes. Its higher cost than LQR comes mostly from settling up to 36 cm off center. Shifting that offset out without retraining brings its cost nearly down to LQR and drops curve lateral error from 13 cm to 2.5 cm.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · SAC (Soft Actor-Critic) · PPO (Proximal Policy Optimization) · LQR (Linear Quadratic Regulator) · RMS (Root Mean Square)
>
> **Original document**: [SAC](../../../05_learning/03_sac/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/05_learning/03_sac/run.py --port 2000` (~15 min). Use `--replot` without a server. Policies are already saved; to retrain, run `python 08_carla/05_learning/learn.py sac` in a PyTorch environment

![CARLA view](results/carla.gif)

The same SAC policy (6000 steps) taking the first city curve (Town10HD) at 10 m/s. Left: as learned; right: with the curve's required steering and slip angle added externally. Recorded with [film_bend.py](../film_bend.py).

## 1. What to Verify

The whole point of experience replay is that real-world driving is expensive. What matters is whether a policy trained on far fewer driving steps still holds up on an unseen car and road.

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| Collecting 1/16 as many new samples cuts driving to ~1/8 | 40000 steps down to 4750 steps | Should be similar even on a different car |
| Less driving does not worsen final cost | 14.6 ± 0.7 vs. 13.9 ± 1.2 | Policies trained on narrower experience may struggle in unfamiliar states |
| Rough convergence leaves cost higher than LQR | LQR 12.65 | Cause was not identified |

## 2. Test Conditions

- **Policies**: Trained with the original `sac.py` unchanged on both the original vehicle and the [CARLA vehicle model](../../00_vehicle_measurement/README.en.md). All runs perform 6000 gradient updates, collecting $n \in \{16, 4, 1\}$ new samples per update. 5 seeds, final policy
- **Straight and curve**: Identical to [PPO's experiment](../02_ppo/README.en.md#2-test-conditions). Straight is the 5 s cost over 10 initial states; curve is the first city curve at 10 m/s. Curve feedforward is applied identically
- **Difference from the original**: Original tables averaged the last five evaluations; here we report the cost of the single final policy actually driven

## 3. Predictions

Results trained on the CARLA vehicle model, evaluated in Chapter 05's environment over 200 initial states:

| $n$ | Total driving steps | Real-time duration | Steps to reach cost 15 (median) | Final cost | LQR |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 16 | 96000 | 80 min | 32000 | 12.5 ± 2.7 | 9.96 |
| 4 | 24000 | 20 min | 9000 | 11.2 ± 1.0 | 9.96 |
| 1 | 6000 | 5 min | 3750 | 12.1 ± 3.3 | 9.96 |

On the original vehicle, steps to cost 15 came out to 40000, 11000, and 4750—identical to the original document. On this vehicle too, cutting $n$ by 16× reduces required driving by roughly 9×.

> **Predictions**
> 1. Policies trained with $n = 1$ perform just as well as $n = 16$ on CARLA straight roads.
> 2. Entering curves as-is drifts outward similarly to LQR.
> 3. Supplying curve feedforward reduces error to ~2 cm, just like PPO.

## 4. Results

![Sample reuse and transfer](results/reuse.png)

Left: learning curves; center: cost on CARLA straight roads; right: five $n = 1$ seeds on the city curve (shaded gray). The table shows policies trained on the CARLA vehicle model; full results are in [results/tables.md](results/tables.md).

| CARLA | Straight cost | Curve [cm], as-is | Curve with feedforward | Runs staying in lane |
| --- | ---: | ---: | ---: | ---: |
| LQR | 11.2 | 22.1 | 1.5 | 2/2 |
| SAC, $n = 16$ | 13.5 ± 2.7 | 33.0 ± 12.4 | 14.2 ± 11.0 | 10/10 |
| SAC, $n = 4$ | 12.1 ± 1.1 | 29.7 ± 9.3 | 10.8 ± 5.5 | 10/10 |
| SAC, $n = 1$ | 13.1 ± 3.4 | 34.5 ± 13.7 | 12.9 ± 12.3 | 10/10 |

| Metric | Original experiment | Prediction | CARLA |
| --- | --- | --- | --- |
| Less driving ($n = 16$ vs. $1$) | 14.6 ± 0.7, 13.9 ± 1.2 | No difference | 13.5 ± 2.7, 13.1 ± 3.4 |
| Curve as-is | None | ~22 cm like LQR | 34.5 ± 13.7 cm |
| Curve with feedforward | None | ~2 cm | **12.9 ± 12.3 cm** |

Prediction 1 holds: differences are smaller than seed variance. Prediction 2 holds only roughly, with higher mean than LQR and large seed-to-seed spread. **Prediction 3 failed**: even with curve feedforward, far more error remains than PPO's 2.2 cm.

## 5. Why It Changed

### The Policy Settles Off Center

Just like [PPO](../02_ppo/README.en.md#5-why-it-changed), SAC's zero-command point is not at the lane center—only whereas PPO was off by at most 4 cm, SAC is off by much more. The car settles at that offset on straight roads, and with curve feedforward it rides along that same offset through curves.

| CARLA-model $n = 1$ seed | 0 | 1 | 2 | 3 | 4 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lateral error where command is 0 [cm] | 11.4 | -10.6 | 2.3 | -35.9 | -5.0 |
| Settling position on CARLA straight [cm] | 11.4 | -10.4 | 2.2 | -35.4 | -4.9 |

### Shifting It Out Eliminates the Error

To confirm this is the cause, we shifted only the input lateral error by that offset without retraining and drove again:

| $n = 1$, CARLA vehicle model | As-is | Centered | LQR |
| --- | ---: | ---: | ---: |
| Ch. 05 environment, cost | 12.1 ± 3.3 | 10.3 ± 0.3 | 9.96 |
| CARLA straight, cost | 13.1 ± 3.4 | **11.3 ± 0.5** | 11.2 |
| CARLA curve with feedforward, lateral RMS [cm] | 12.9 ± 12.3 | **2.5 ± 0.8** | 1.5 |

Both most of the excess cost and the seed-to-seed variance disappear together. Environment costs for $n = 16$ and $n = 4$ likewise drop to 10.2 ± 0.6 and 10.0 ± 0.6. For policies trained on the original vehicle, $n = 1$ curve error drops from 12.4 ± 5.8 cm to 2.5 ± 0.7 cm.

Thus SAC's rough finish is not a globally poor policy—it is largely **a single shifted zero point**. Why SAC develops a much larger bias than PPO was not investigated.

**Takeaway**: On this three-state problem, 5 minutes of driving sufficed. Before deploying a learned policy, simply **checking whether zero error gives zero command** fixes the biggest error for free.

## 6. Limitations

- **Trained in the analytic model**: "5 minutes" converts environment steps to real time; we did not train directly inside CARLA, where early policies leave the road.
- **Centering requires knowing one exact answer**: We could subtract the bias only because we know beforehand that zero error must produce zero steering.
- **Starts are not bit-identical**: Straight-road starting position varies by up to 2.7 cm for $n = 16$ (under 0.2 cm for the rest).
- **Only 5 seeds**: Small differences across $n$ cannot be resolved statistically.
