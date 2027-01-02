<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Controller Comparison

> **One-line summary**: Compare five controllers using the same vehicle, the same road, and the same tuning procedure.
>
> **Abbreviations**: PID (Proportional-Integral-Derivative) · LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · RMS (Root Mean Square) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [PID](../01_pid/README.en.md), [Pure Pursuit](../02_pure_pursuit/README.en.md), [Stanley](../03_stanley/README.en.md), [LQR](../04_lqr/README.en.md), [MPC](../05_mpc/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 02_control/06_comparison/run.py` (approx. 1–2 min)
>
> **Try it yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/control_comparison/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/06_comparison/README.md)

## 1. What Is Being Compared

| Controller | Information Used | Curvature Handling | Constraint Awareness | Tuning Parameters |
| --- | --- | --- | --- | --- |
| PID | Lateral error | None | None | $k_p, k_i, k_d$ |
| Pure Pursuit | One lookahead point | Indirect | None | $l_d$ |
| Stanley | Front-axle error and heading | Indirect | None | $k$ |
| LQR | Error state | Current position | None | $q, r$ |
| MPC | Error state, future prediction | 1.5 s ahead | Steering angle, steering rate | $q, r$ |

![Animated example](results/animation.gif)

This shows the vehicles starting with a 3 m lateral offset after being tuned only under zero initial error. PID, Pure Pursuit, and LQR leave the path, Stanley returns slowly, and MPC recovers quickly.

## 2. Fair Comparison Method

Conclusions in controller comparisons can easily flip depending on how parameters are tuned, so the tuning procedure was fixed.

- Tune every controller solely on the **lane-change** road, and evaluate it on an unseen **S-curve** road.
- From a fixed set of candidates, select the parameters with the lowest score below, considering both tracking accuracy and smoothness:

$$
\text{Score} = \text{Lateral Error RMS [m]} + 0.005 \times \text{Steering Rate RMS [deg/s]}
$$

Two tuning setups were tested:

| Name | Initial Lateral Error Used for Tuning |
| --- | --- |
| **nominal** | 0 m |
| **robust** | 0 m and 1 m |

The vehicle speed is 10 m/s. Selected parameters and full metrics are listed in [results/tables.md](results/tables.md).

## 3. Nominal Tuning: Accurate but Dangerous

Values are lateral error RMS [m].

| Controller | S-curve | S-curve, 1 m initial offset | S-curve, 3 m initial offset |
| --- | ---: | ---: | ---: |
| PID | 0.0252 | **Failed** (5.30) | **Failed** (5.43) |
| Pure Pursuit | 0.0090 | 0.156 | **Failed** (18.70) |
| Stanley | 0.0257 | 0.514 | 1.575 |
| LQR | 0.0002 | **Failed** (9.47) | **Failed** (7.84) |
| MPC | 0.0003 | 0.144 | 0.520 |

![Nominal tuning results](results/nominal.png)

Looking at the first column alone, LQR is the most accurate. However, even when starting just 1 m off the path, it fails to return. Because it was tuned only with zero initial error, the gain grew all the way to the upper bound of the candidate range, and that large gain hit the steering rate limit. The underlying mechanism is explained in [Section 6.2 of LQR](../04_lqr/README.en.md#62-why-large-gains-are-dangerous).

Stanley did not fail, but conversely its gain was selected too small, causing it to recover very slowly.

MPC—which accounts for the steering rate limit—was the only controller to perform well across all three scenarios under the same tuning.

## 4. Robust Tuning: Mostly Resolved

| Controller | S-curve | S-curve, 1 m initial offset | S-curve, 3 m initial offset | S-curve Steering Rate RMS [deg/s] | Avg. Computation Time [ms] |
| --- | ---: | ---: | ---: | ---: | ---: |
| PID | 0.0525 | 0.153 | **Failed** (4.84) | 1.73 | 0.02 |
| Pure Pursuit | 0.0122 | 0.167 | 0.528 | 1.26 | 0.03 |
| Stanley | 0.0273 | 0.168 | 0.534 | 1.48 | 0.02 |
| LQR | 0.0121 | 0.160 | 0.526 | 1.39 | 0.04 |
| MPC | 0.0053 | 0.161 | 0.533 | 1.39 | 0.19 |

![Robust tuning results](results/robust.png)

Simply adding a single 1 m initial error case to the tuning enables both LQR and Pure Pursuit to recover even from a 3 m offset. Apart from PID, recovery performance from large offsets is nearly identical across controllers—in this regime, the physical steering limits appear to govern performance more than the controller itself.

During nominal tracking, MPC's error is less than half that of the next-best controller, LQR.

## 5. Conclusion

1. **Tuning conditions matter as much as the algorithm.** The exact same LQR can be either the most accurate or fail completely depending on the tuning conditions.
2. **MPC's main advantage is robustness to tuning mistakes rather than peak accuracy.** Because constraints are embedded in the model, it remained safe under both tuning setups.
3. **Pure Pursuit performs remarkably well given its simplicity.** With a single parameter, it achieves accuracy comparable to LQR under robust tuning.

| Situation | Recommendation |
| --- | --- |
| First implementation or low-speed driving | Pure Pursuit |
| Limited compute resources with an accurate model | LQR (tuned including large initial offsets) |
| Driving near handling limits or when constraints are critical | MPC |

## 6. Experiments

- Only a single speed of 10 m/s is tested, using a vehicle model without tire slip.
- Exact state knowledge is assumed; measurement noise and estimation errors are not considered.
- The LQR and MPC models know the exact parameters of the simulated vehicle; on a real vehicle, this advantage diminishes.
- PID has no curvature feedforward; adding it could reduce tracking error on the S-curve road.
- Computation times are measured in Python on a single PC and should only be taken as relative magnitudes.

## References

**Papers**

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>A report comparing Pure Pursuit, Stanley, and LQR-family controllers under identical conditions—closest in structure to this document.
2. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([Free preprint](https://arxiv.org/abs/1604.07446))<br>A survey summarizing each controller's assumed model and stability conditions in a table.
3. A. Sorniotti, P. Barber, S. De Pinto, [Path Tracking for Automated Driving: A Tutorial on Control System Formulations and Ongoing Research](https://doi.org/10.1007/978-3-319-31895-0_5), Automated Driving, Springer, 2016<br>A tutorial explaining controller formulations step by step.
