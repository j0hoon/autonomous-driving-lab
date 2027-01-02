<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PPO: CARLA Experiments

> **One-line summary**: PPO trained on straight roads transfers directly to CARLA. At large errors, having experienced steering-rate saturation lets it beat LQR here too. However, never having seen curves, it drifts out by 23 cm—which drops to 2 cm when curve feedforward is supplied externally. At small errors, it loses because each seed settles up to 4 cm off center; shifting out that offset makes it match LQR.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · PPO (Proximal Policy Optimization) · LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · RMS (Root Mean Square)
>
> **Original document**: [PPO](../../../05_learning/02_ppo/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/05_learning/02_ppo/run.py --port 2000` (~6 min). Use `--replot` without a server. Policies are already saved; to retrain, run `python 08_carla/05_learning/learn.py ppo` in a PyTorch environment (~2 min)

![CARLA view](results/carla.gif)

The same PPO policy taking the first city curve (Town10HD) at 10 m/s. Left: as learned; right: with the curve's required steering and slip angle added externally. Recorded with [film_bend.py](../film_bend.py).

## 1. What to Verify

This is a sim-to-car transfer exercise for a learned policy. Chapter 05's environment contained only a straight road and a simplified vehicle.

| Original conclusion | Original experiment value (cost) | Why it may differ in CARLA |
| --- | --- | --- |
| Under a steering-rate limit, PPO beats LQR | LQR 12.65, MPC 11.48, PPO 11.66 ± 0.05 | This car's steering is 2.4× faster, so it hits the rate limit less often |
| At small errors, LQR wins | At 0.1× scale: LQR 10.66, PPO 11.33 ± 1.00 | Should remain the same |
| No guarantees outside the training distribution | Not tested | Curves were never seen during training |

## 2. Test Conditions

- **Policies**: Trained with the original `ppo.py` unchanged on two vehicle models, 5 seeds each:
  - **Original vehicle**: Wheelbase 2.7 m, steering lag 0.2 s, steering rate 60 deg/s
  - **CARLA vehicle model**: Wheelbase 3.005 m, lag 0.057 s, 146 deg/s—[measured parameters](../../00_vehicle_measurement/README.en.md) plugged into the same environment
- **Baselines**: LQR and MPC with the same cost, summing $e^2 + \theta_e^2 + 10\delta_{cmd}^2$ over 5 s as in the original
- **Straight road**: Town04 highway at 10 m/s. All policies share the exact same 10 initial states combining lateral offsets up to 1.5 m with brief steering perturbations. The 0.1× scale shrinks these initial states by 1/10
- **Curves**: First curve of downtown Town10HD (radius 40 m entry, 51 m exit) and Town04 highway (~90 m), both driven at the training speed of 10 m/s
- **Difference from the original**: 10 initial states instead of 200. Because a moving CARLA car's heading cannot be set arbitrarily, the initial state distribution differs; hence Chapter 05 costs and CARLA costs are not compared directly

Curves are driven in two modes:

| Mode | Policy input | Command |
| --- | --- | --- |
| As-is | $e$, $\theta_e$, $\delta$ | $u = \pi(e, \theta_e, \delta)$ |
| Curve feedforward | $e$, $\theta_e - \kappa v^2/(cg)$, $\delta - \delta_{ff}$ | $u = \delta_{ff} + \pi(\cdot)$, $\delta_{ff} = \arctan(L\kappa)$ |

The second row makes the curve feel **like a straight road** to the policy without retraining.

## 3. Predictions

**In the training environment.** Costs computed in Chapter 05's environment with this car's parameters over 200 initial states, normalized by scale².

| Vehicle | Rate limit | Scale | LQR | MPC | PPO | Seeds beating LQR |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Original | 60 deg/s | 1 | 12.65 | 11.48 | 11.66 ± 0.05 | 5/5 |
| Original | 60 deg/s | 0.1 | 10.66 | 10.66 | 11.33 ± 1.00 | 0/5 |
| CARLA model | 146 deg/s | 1 | 9.96 | 9.47 | 9.37 ± 0.09 | 5/5 |
| CARLA model | None | 1 | 8.67 | 8.67 | 8.87 ± 0.09 | 0/5 |
| CARLA model | 146 deg/s | 0.1 | 8.76 | 8.76 | 12.29 ± 5.92 | 0/5 |

The first two rows reproduce Chapter 05. Even with faster steering, the rate limit still activates; removing the limit lets LQR win here as well.

**In curves.** Near the centerline, the policy learned nearly the same linear slope as LQR ($K_1$: LQR 0.28, PPO 0.26–0.30). Thus it should drift out in curves just like [LQR Eq. (1)](../../02_control/04_lqr/README.en.md#3-predictions): 34 cm in the back half (51 m radius) when trained on the CARLA model, and 48 cm when trained on the original vehicle (whose larger $\delta$ gain to damp slow steering causes greater drift).

> **Predictions**
> 1. At large errors, PPO still beats LQR in CARLA, by about 6% instead of the original 8%.
> 2. At small errors, LQR wins and PPO varies widely across seeds.
> 3. Entering the curve as-is drifts out by 34 cm (CARLA model) and 48 cm (original model) in the exit half; supplying curve feedforward eliminates it.
> 4. Policies trained on the CARLA model outperform those trained on the original vehicle.

## 4. Results

![PPO transfer](results/transfer.png)

Left: learned policy (steering command vs. lateral error); center: CARLA straight road; right: lateral error on the city curve (shaded gray). "CARLA vehicle" in the table below denotes policies trained on the CARLA vehicle model. Full tables are in [results/tables.md](results/tables.md).

| Metric | Original experiment | Prediction | CARLA |
| --- | --- | --- | --- |
| Straight, large-error cost (original model) | LQR 12.65, PPO 11.66 ± 0.05 | PPO wins | LQR 11.24, PPO 10.81 ± 0.06 |
| Straight, large-error cost (CARLA model) | None | PPO 6% lower | LQR 11.14, MPC 10.37, PPO 10.58 ± 0.11 (**5% lower**) |
| Straight, small-error cost (CARLA model) | None | LQR wins | LQR 9.35, PPO 12.96 ± 6.10 |
| City curve back-half offset, as-is | None | 34 cm (orig 48 cm) | 34.6 ± 1.7 cm (orig 47.2 ± 2.5 cm) |
| City curve lateral RMS, as-is | None | | LQR 22.1 cm, PPO 23.2 ± 1.1 cm |
| City curve lateral RMS, with feedforward | None | Vanishes | LQR 1.5 cm, PPO **2.2 ± 1.1 cm** |

The highway curve behaves identically: PPO RMS is 16.6 ± 1.4 cm as-is and 1.7 ± 1.3 cm with feedforward. Every run stayed inside the lane.

Predictions 1–3 hold. Prediction 4 is **only half right**: training on the CARLA model helps on large errors and uncompensated curves, yet at small errors the original-vehicle policy has lower cost (10.38 ± 0.99) and is no worse on feedforward curves (1.8 ± 0.4 cm). The reason is per-seed bias, shown next.

## 5. Why It Changed

### Each Seed Settles at a Different Offset

LQR outputs exactly 0 when error is 0. A neural network has no such guarantee: each seed's zero-command point sits slightly off center, and the car settles right there.

| CARLA-model seed | 0 | 1 | 2 | 3 | 4 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lateral error where command is 0 [cm] | -3.9 | -0.3 | 0.8 | -0.4 | -1.8 |
| Settling position in CARLA [cm] | -3.9 | -0.3 | 0.8 | -0.4 | -1.8 |

To verify this explains the small-error loss, we shifted the input lateral error by that exact offset **without retraining**. In Chapter 05's environment, 0.1× cost dropped from 12.29 ± 5.92 to 8.77 ± 0.00—matching LQR (8.76). Everything else was already learned just like LQR. A 4 cm bias is invisible against a 1.5 m initial error, but dominates the cost when starting at 15 cm.

### Curves Can Be Added Externally

A straight-trained policy's blindness to curves is identical to LQR's blindness to curves, so its curve offset follows LQR's formula and yields to the exact same fix: add what is already known (curve feedforward) analytically, and leave only the residual to the policy.

**Takeaway**: Outside steering-rate saturation, the learned policy behaves like LQR—inheriting both LQR's weakness in curves and its fix, plus one extra flaw: **a per-seed bias**.

## 6. Limitations

- **Large-error starts are not bit-identical**: At 1× scale, initial position varies up to 1.5 cm across runs (under 0.1 cm at 0.1×).
- **Single speed**: Tested only at the 10 m/s training speed; behavior at other speeds is unverified.
- **Ground-truth state**: Uses exact CARLA state; realistic localization noise would mask a few centimeters of bias.
- **No curve retraining**: Training a policy with curvature as an input was not tested.
