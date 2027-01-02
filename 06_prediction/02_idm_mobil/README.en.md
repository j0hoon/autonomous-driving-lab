<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IDM and MOBIL

> **One-line summary**: Determine acceleration from the gap to the lead vehicle (IDM), and decide lane changes by comparing personal gain against the cost to others (MOBIL).
>
> **Name**: IDM = Intelligent Driver Model · MOBIL = Minimizing Overall Braking Induced by Lane changes
>
> **Abbreviations**: CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [IMM Tracking and Short-Term Prediction](../01_imm/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 06_prediction/02_idm_mobil/run.py`
>
> **Try it**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/idm_mobil/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/06_prediction/02_idm_mobil/README.md)

![What IDM and MOBIL observe](../../assets/figures/idm_mobil.svg)

## 1. Intuition

In the previous chapter, surrounding vehicles moved along predetermined paths. Real drivers **react**. They brake when someone cuts in, and accelerate when the road ahead opens up. To model other drivers this way, we need a behavioral rule.

IDM is the sum of two desires: reaching a desired speed, and keeping a safe distance from the lead vehicle. The equation fits on one line with only five parameters. Yet this simple rule produces real-world traffic jams—congestion that appears out of nowhere with no accident or roadwork.

The question is this: **When everyone follows the exact same rule, why do traffic jams form, and what makes them disappear?**

![Animated example](results/animation.gif)

The same number of vehicles circle the same ring road. Drivers on the left are sluggish, while those on the right are agile. Initially, only one vehicle is nudged slightly forward. Red dots indicate stopped vehicles.

## 2. Problem Formulation

- **Inputs**: Ego speed $v$, gap to lead vehicle $s$, lead vehicle speed $v_l$. For lane changes, the preceding and following vehicles in the adjacent lane are also used.
- **Outputs**: Acceleration, and whether to change lanes.
- **Assumptions**: Zero reaction delay. Lane changes happen instantaneously.

| Symbol | Meaning | Value |
| --- | --- | --- |
| $v_0$ | Desired speed | 30 m/s |
| $T$ | Desired time headway | 1.2 s |
| $a$ | Maximum acceleration (smaller means more sluggish) | 0.6–2.5 m/s² |
| $b$ | Comfortable deceleration | 1.5 m/s² |
| $s_0$ | Minimum standstill gap | 2 m |
| $p$ | Politeness factor (weight on others' loss relative to one's own) | 0–1 |
| $b_{safe}$ | Maximum safe braking imposed on the new follower | 3 m/s² |

## 3. Derivation

**Step 1. Define the desired gap.** Start with the standstill gap, add the time headway distance, and add the braking distance needed when approaching a slower lead vehicle.

$$
s^\ast = s_0 + vT + \frac{v(v - v_l)}{2\sqrt{ab}} \qquad (1)
$$

**Step 2. Combine the two desires.** Acceleration drops as speed approaches the desired speed and as the actual gap shrinks below the desired gap.

$$
\dot{v} = a\left[1 - \left(\frac{v}{v_0}\right)^4 - \left(\frac{s^\ast}{s}\right)^2\right] \qquad (2)
$$

When all vehicles travel at the same steady speed, $\dot{v} = 0$, which fixes the equilibrium gap:

$$
s_e(v) = \frac{s_0 + vT}{\sqrt{1 - (v/v_0)^4}} \qquad (3)
$$

**Step 3. Track small perturbations.** Linearize Eq. (2) around the equilibrium in Eq. (3). Let the partial derivatives with respect to gap, ego speed, and approaching speed be $f_s > 0$, $f_v < 0$, and $f_\Delta < 0$. If the lead vehicle's speed oscillates at angular frequency $\omega$, the ego vehicle's speed oscillates with the following gain:

$$
|G(\omega)|^2 = \frac{f_s^2 + f_\Delta^2\omega^2}{(f_s - \omega^2)^2 + (f_v + f_\Delta)^2\omega^2} \qquad (4)
$$

**Step 4. Set the lane-change conditions.** First, it must be safe. After the ego vehicle moves in, the new follower's acceleration $\tilde{a}_n$ must satisfy

$$
\tilde{a}_n \ge -b_{safe} \qquad (5)
$$

Second, there must be a net incentive. Let $c$ denote the ego vehicle, $n$ the new follower, and $o$ the old (current) follower, with tildes denoting values after the lane change:

$$
(\tilde{a}_c - a_c) + p\left[(\tilde{a}_n - a_n) + (\tilde{a}_o - a_o)\right] > 0.2 \qquad (6)
$$

Because it only compares accelerations, MOBIL can be paired with any car-following model.

## 4. Analysis and Predictions

**Traffic jams grow whenever the gain exceeds 1.** A gain of 1.04 looks negligible, but across 40 vehicles it amplifies by $1.04^{40} \approx 4.8\times$. Solving Eq. (4) in the low-frequency limit ($\omega \to 0$) yields the string-stability condition where all perturbations decay:

$$
f_v^2 + 2f_vf_\Delta \ge 2f_s \qquad (7)
$$

This means the sensitivity to speed must be sufficiently larger than the sensitivity to gap $f_s$. Increasing $a$ makes the left-hand side grow nearly quadratically while the right-hand side grows linearly, so **more agile drivers yield more stable traffic**.

**MOBIL safety is directly guaranteed by Eq. (5).** At the moment of a lane change, the follower's deceleration cannot exceed $b_{safe}$.

> **Predictions**
> 1. At 10 m/s, perturbations grow if $a$ is below 1.40 m/s². This threshold decreases at higher speeds.
> 2. On a 22-vehicle ring road with $a = 0.6$, phantom jams form spontaneously and the average speed drops below the uniform-flow speed. With $a = 2.5$, no jam forms.
> 3. Increasing politeness $p$ reduces lane changes and increases the overall average speed.

## 5. Implementation

[idm.py](idm.py) consists purely of Eqs. (1) and (2).

```python
def idm(v, gap, v_lead, p=Driver()):
    wanted_gap = p.min_gap + np.maximum(0.0, v * p.headway + v * (v - v_lead) / (2.0 * np.sqrt(p.accel * p.brake)))  # Eq. (1)
    return p.accel * (1.0 - (v / p.wanted_speed) ** 4 - (wanted_gap / gap) ** 2)                                     # Eq. (2)
```

[mobil.py](mobil.py) computes the accelerations of four neighboring vehicles for each car twice: "staying in lane" vs. "after changing lanes."

```python
pushed = self.accel(new_follower, i)
if pushed < -rule.safe_brake:                                                        # Eq. (5)
    return False, pushed
gain = self.accel(i, new_lead) - self.accel(i, lead)
others = pushed - self.accel(new_follower, new_lead) + self.accel(follower, lead) - self.accel(follower, i)
return gain + rule.politeness * others > rule.threshold, pushed                      # Eq. (6)
```

## 6. Experiments

Full tables are available in [results/tables.md](results/tables.md).

### 6.1 Amplification per Vehicle

![Perturbation gain](results/gain.png)

Parameters are 10 m/s and $a = 0.6$. The lead vehicle's speed was oscillated by 0.05 m/s, and adjacent vehicles were compared.

| Oscillation Period [s] | Predicted Gain | Measured |
| ---: | ---: | ---: |
| 10 | 0.629 | 0.636 |
| 20 | 0.942 | 0.946 |
| 30 | 1.029 | 1.031 |
| 45 | 1.042 | 1.043 |
| 90 | 1.018 | 1.019 |

Eq. (4) holds. Fast oscillations die out, while **only slow oscillations survive and grow**. In the right panel, the lead vehicle slows down by 1 m/s and recovers. The disturbance barely changes over the first few cars, then grows to 1.31 m/s at the 20th car and 1.86 m/s at the 40th car. The front driver has no idea what they triggered behind them.

### 6.2 How Agile Do Drivers Need to Be?

![Stability boundary](results/stability.png)

A 100-vehicle ring was slightly perturbed, and we checked after 40 minutes whether the disturbance had grown.

| Speed [m/s] | Predicted: Stabilizing $a$ [m/s²] | Measured [m/s²] |
| ---: | ---: | ---: |
| 5 | 1.45 | 1.41 |
| 10 | 1.40 | 1.35 |
| 15 | 1.19 | 1.14 |
| 20 | 0.77 | 0.74 |
| 25 | 0.31 | 0.30 |

Prediction 1 holds. Measured thresholds are 3–5% lower because the ring length is finite: Eq. (7) assumes infinitely long wavelengths, which cannot fit on the ring.

### 6.3 Phantom Traffic Jams

![Ring road](results/ring.png)

22 vehicles on a 260 m ring road, starting with one vehicle displaced 1 m forward.

| $a$ [m/s²] | Uniform-Flow Speed [m/s] | Actual Mean Speed [m/s] | Speed Range [m/s] | Jam Wave Speed [m/s] |
| ---: | ---: | ---: | ---: | ---: |
| 0.6 | 4.43 | **2.58** | 0.00 – 9.14 | -2.8 |
| 2.5 | 4.43 | 4.43 | 4.43 – 4.43 | - |

Prediction 2 holds. Sluggish drivers lose 42% of their average speed. The jam propagates backward against the flow of traffic, because vehicles exit the front of the jam while new ones join the back. The exact same phenomenon occurred in a 2008 Japanese experiment with 22 real cars driving on a circular track.

### 6.4 Lane Changing

24 vehicles on a two-lane road, 6 of which are trucks aiming for 18 m/s. Results are averaged over 20 different initial layouts, where $\pm$ denotes the standard error of the mean.

| Rule | Mean Speed [m/s] | Lane Changes | Max Follower Decel at Cut-in [m/s²] | Min Gap [m] |
| --- | ---: | ---: | ---: | ---: |
| No lane changes | 17.89 ± 0.01 | 0 | - | 24.7 |
| $p = 0$ | 19.56 ± 0.51 | 98 | 3.00 | 1.4 |
| $p = 0.2$ | 19.53 ± 0.53 | 62 | 3.00 | 1.5 |
| $p = 1$ | **22.20 ± 0.32** | 80 | 1.79 | 1.8 |
| $p = 0$, $b_{safe} = 9$ | 20.22 ± 0.56 | 201 | 9.00 | 0.8 |

Prediction 3 holds for speed at $p = 1$: treating others' losses as one's own raises the **overall average speed** by 13%. However, the prediction that lane changes would steadily decrease was wrong—they dropped at $p = 0.2$ and then rose again at $p = 1$. This happens because Eq. (6) also counts others' gains: drivers actively move out of the way when a faster car approaches from behind. At $p = 0.2$, the average speed shows no difference from the selfish baseline.

Relaxing the safety constraint causes followers to slam on the brakes at 9 m/s² and doubles the number of lane changes, while speed remains unchanged within the error margin. The bound in Eq. (5) was strictly satisfied, with zero collisions.

**Summary**: Traffic is not simply the sum of individual drivers. Every vehicle can behave calmly on its own while the platoon as a whole becomes unstable, and rules that consider others end up benefiting oneself as well.

## 7. Limitations

- **No reaction delay**: Adding human reaction time raises the stability threshold further. The relationship between safety distance and delay is covered in [Safety Filter](../../02_control/07_safety_filter/README.en.md).
- **Homogeneous drivers**: Real traffic mixes agile and sluggish drivers, requiring parameter estimation for each surrounding vehicle.
- **Instantaneous lane changes**: Real lane changes take 3–5 seconds, occupying both lanes during the maneuver.

## 8. Check Your Understanding

1. If an autonomous vehicle looks ahead beyond the immediate lead vehicle to cars further upstream, does it help reduce traffic jams?

<details><summary>Answer</summary>

Yes. The gain in Eq. (4) applies when reacting only to the immediate lead vehicle. Reacting in advance to the speeds of vehicles several positions ahead avoids receiving the disturbance after it has already been amplified in between.

</details>

2. If the number of vehicles on the 260 m ring is reduced from 22 to 12, no jam forms even at $a = 0.6$. Yet at that equilibrium speed of 12.4 m/s, the stability boundary from Eq. (7) is 1.33 m/s². Is this a contradiction?

<details><summary>Answer</summary>

No. Eq. (7) is the condition for an infinitely long platoon. Even the longest perturbation that can fit on a 12-vehicle ring is still a short-wavelength disturbance whose gain is below 1, so it decays. If you increase the vehicle count one by one in the viewer, jams begin to grow starting at 14 vehicles.

</details>

## References

**Papers**

1. M. Treiber, A. Hennecke, D. Helbing, [Congested Traffic States in Empirical Observations and Microscopic Simulations](https://doi.org/10.1103/PhysRevE.62.1805), Physical Review E, 2000 ([Open access preprint](https://arxiv.org/abs/cond-mat/0002177))<br>Original paper introducing IDM and comparing it against empirical highway traffic jams.
2. A. Kesting, M. Treiber, D. Helbing, [General Lane-Changing Model MOBIL for Car-Following Models](https://doi.org/10.3141/1999-10), Transportation Research Record, 2007<br>Original paper introducing MOBIL, including Eqs. (5) and (6).
3. R. E. Wilson, J. A. Ward, [Car-Following Models: Fifty Years of Linear Stability Analysis](https://doi.org/10.1080/03081060.2011.530826), Transportation Planning and Technology, 2011<br>A survey summarizing linear stability conditions such as Eq. (7) across car-following models.

**Further Reading**

- Y. Sugiyama et al., [Traffic Jams without Bottlenecks](https://doi.org/10.1088/1367-2630/10/3/033001), New Journal of Physics, 2008: Ring-road experiment creating phantom traffic jams with 22 real cars.
- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv): Reinforcement learning environment where surrounding vehicles are driven by IDM and MOBIL.
