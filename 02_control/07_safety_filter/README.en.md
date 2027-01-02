<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Safety Filter: CBF and RSS

> **One-line summary**: Keep any controller as is, and modify its command only as much as necessary before it is too late to prevent a collision.
>
> **Name**: CBF = Control Barrier Function · RSS = Responsibility-Sensitive Safety, a set of rules defining accident responsibility mathematically
>
> **Abbreviations**: QP (Quadratic Programming) · MPC (Model Predictive Control) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [MPC](../05_mpc/README.en.md) · **Run**: `pip install -e .` at the repository root, then `python 02_control/07_safety_filter/run.py`
>
> **Try it**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/safety_filter/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/02_control/07_safety_filter/README.md)

![Safety filter structure and safe set](../../assets/figures/safety_filter.svg)

## 1. Intuition

The controllers we have seen so far only learned how to follow a path well. Even if there is a wall ahead, they keep following it. Instead of rewriting safety rules inside every controller, we insert a single **filter** between the controller and the vehicle.

Normally, the filter does nothing. It intervenes only at the last moment when failing to act now would make even full braking too late. So the key question is: **How should we define "not too late yet"?** A definition that sounds plausible at first can actually send the vehicle straight into the wall.

![Animated example](results/animation.gif)

All three cars try to maintain 20 m/s. Even though the middle car has a filter enforcing a "1-second gap ahead," it still hits the wall.

## 2. Problem Formulation

- **Inputs**: Gap to the vehicle ahead $d$, ego speed $v$, lead vehicle speed $v_l$, desired acceleration from the controller $u_{nom}$
- **Output**: Actual acceleration command $u$
- **Assumptions**: Gap and speeds are known exactly; motion is purely longitudinal on a straight line

| Symbol | Meaning | Value |
| --- | --- | --- |
| $b$ | Braking deceleration the ego vehicle can always achieve | 5 m/s² |
| $a_{max}$ | Maximum acceleration of the ego vehicle | 2 m/s² |
| $b_l$ | Maximum braking deceleration of the lead vehicle | 8 m/s² |
| $\rho$ | Reaction time | 0–1 s |
| $h$ | Barrier function; remaining safety margin | m |
| $\alpha$ | Rate at which the margin is allowed to shrink | 0.3–50 1/s |
| $T$ | Time headway | 1 s |

## 3. Mathematical Derivation

**Step 1. Express safety as a single inequality.** Define a state as safe if $h \ge 0$. The first candidate that comes to mind is time headway.

$$
h_T = d - Tv \qquad (1)
$$

**Step 2. Work backward from the worst case.** Suppose the lead vehicle brakes hard at $b_l$, while the ego vehicle accelerates unaware for $\rho$ seconds and then brakes at $b$. The minimum gap that still avoids a collision is the RSS distance.

$$
d_{RSS} = v\rho + \frac{a_{max}\rho^2}{2} + \frac{(v + a_{max}\rho)^2}{2b} - \frac{v_l^2}{2b_l}, \qquad h_R = d - d_{RSS} \qquad (2)
$$

For a stationary wall ($v_l = 0$) with no delay ($\rho = 0$), this reduces to the stopping-distance barrier $h = d - v^2/(2b)$.

**Step 3. Bound how fast the margin can shrink.** By forcing $h$ to decrease more slowly as it gets closer to 0, it can never cross 0.

$$
\dot{h} \ge -\alpha h \qquad (3)
$$

If this condition holds, then $h(t) \ge h(0)e^{-\alpha t}$, so a vehicle that starts safe remains safe.

**Step 4. Modify the command as little as possible.** This is a QP that minimizes the deviation from the desired command.

$$
\min_u (u - u_{nom})^2 \quad \text{s.t. Eq. (3)}, \quad -b \le u \le a_{max} \qquad (4)
$$

Because there is only one decision variable, the closed-form solution follows immediately. Splitting the rate of change of $h$ into the drift term $r$ (without ego input) and the input term $-wu$ gives

$$
u = \text{clip}\left(\min\left(u_{nom}, \frac{\alpha h + r}{w}\right), -b, a_{max}\right) \qquad (5)
$$

| Barrier | $r$ | $w$ |
| --- | --- | --- |
| Time headway $h_T$ | $v_l - v$ | $T$ |
| RSS $h_R$ | $-v$ | $\rho + (v + a_{max}\rho)/b$ |

Notice that $r$ for RSS does not depend on the lead vehicle's deceleration. Because the worst case is already assumed, we do not need to measure the lead vehicle's acceleration.

## 4. Analysis and Predictions

**The stopping-distance barrier is always feasible within braking limits.** When $\rho = 0$, the constraint is $u \le b(\alpha h/v - 1)$. Whenever $h \ge 0$, the right-hand side is greater than or equal to $-b$.

**The time-headway barrier is not.** At $h_T = 0$, the required deceleration is $v/T$. At high speeds, this exceeds $b$. Solving for the trajectory approaching a wall while holding Eq. (3) at equality gives the peak required deceleration:

$$
\frac{v_0}{T}(\alpha T)^{1/(1 - \alpha T)} \qquad (6)
$$

When $\alpha T = 1$, this becomes $v_0/(eT)$. When $\alpha$ is very large, the filter waits until the gap shrinks to $Tv$, so the vehicle collides whenever the stopping distance $v^2/(2b)$ exceeds $Tv$, i.e., for $v > 2bT = 10$ m/s.

**Unmodeled delay turns directly into overshoot distance.** If a filter unaware of delay encounters a wall at the distance it considers barely safe, the vehicle travels an extra $v\rho$ into the unsafe region.

> **Predictions**
> 1. The stopping-distance barrier stops in front of the wall at every speed. With $\alpha = 1$, the time-headway barrier runs out of braking capacity starting at 13.6 m/s, and for very large $\alpha$ it collides starting at 10 m/s.
> 2. $\alpha$ governs the intervention point rather than safety itself. At constant speed, the filter intervenes at gap $v^2/(2b) + v/\alpha$.
> 3. Ignoring delay $\rho$ causes an overshoot of $v\rho$, whereas including it in Eq. (2) eliminates the overshoot.

## 5. Implementation

Here is the core of [safety_filter.py](safety_filter.py). A barrier is a function that returns $(h, r, w)$.

```python
def rss_barrier(delay, limits=Limits()):
    return lambda gap, v, v_lead: (gap - rss_distance(v, v_lead, delay, limits),                 # Eq. (2)
                                   -v, delay + (v + limits.accel * delay) / limits.brake)

def safe_command(wanted, barrier, alpha, limits=Limits()):
    h, rate, weight = barrier
    bound = (alpha * h + rate) / max(weight, 0.05)                                               # Eq. (5)
    return float(np.clip(min(wanted, bound), -limits.brake, limits.accel))
```

The `0.05` floor is essential. Near a standstill, $w = v/b$ approaches 0, causing a filter running every 0.01 s to chatter between acceleration and braking.

## 6. Experiments

**Conditions**: Control period 0.01 s, straight road. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Same Wall, Different Definitions

![Stopping before a wall](results/wall.png)

Here $\alpha = 1$ and $T = 1$. Negative gaps mean the vehicle crossed past the wall.

| Speed [m/s] | Predicted: Required Decel [m/s²] | Measured: Demanded Decel [m/s²] | Time-Headway Min Gap [m] | Stopping-Distance Min Gap [m] |
| ---: | ---: | ---: | ---: | ---: |
| 10 | 3.68 | 3.69 | 0.00 | 0.00 |
| 13 | 4.78 | 4.80 | 0.00 | 0.00 |
| 15 | 5.52 | 5.98 | 0.00 | 0.00 |
| 20 | 7.36 | 13.15 | **-3.16** | 0.00 |
| 25 | 9.20 | 25.52 | **-15.52** | 0.00 |

Eq. (6) holds up to 13 m/s. Beyond that, braking saturates at 5 m/s², breaking the assumption behind the formula, and the demanded deceleration grows uncontrollably. In the left plot, the orange curve is already too late the moment it crosses the gray dashed line.

| $\alpha$ [1/s] | Predicted: Speed Where Braking Saturates [m/s] | Measured [m/s] | Speed Where Collision Begins [m/s] |
| ---: | ---: | ---: | ---: |
| 1 | 13.6 | 13.5 | 17.5 |
| 3 | 8.7 | 8.6 | 12.4 |
| 10 | 6.5 | 6.4 | 10.7 |
| 50 | 5.4 | 5.3 | 10.2 |

Prediction 1 holds. The collision threshold also converges toward 10 m/s as $\alpha$ increases.

### 6.2 $\alpha$ Governs Ride Comfort

![Intervention distance](results/alpha.png)

| $\alpha$ [1/s] | Predicted: Intervention Gap [m] | Measured [m] | Max Deceleration [m/s²] |
| ---: | ---: | ---: | ---: |
| 0.3 | 106.7 | 106.6 | 2.84 |
| 1 | 60.0 | 59.8 | 4.69 |
| 10 | 42.0 | 41.8 | 5.00 |

Prediction 2 holds. All five cases stopped before the wall; the only difference was how early and how smoothly the brakes were applied.

### 6.3 Reaction Delay

While driving at 20 m/s, a wall appears at the exact distance the barrier considers "barely safe."

| Reaction Delay [s] | Predicted: Ignoring Delay [m] | Measured [m] | RSS Barrier Min Gap [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | -2.0 | -2.00 | -0.01 |
| 0.5 | -10.0 | -10.00 | -0.03 |
| 1 | -20.0 | -20.00 | -0.06 |

Prediction 3 holds. CBF safety guarantees only hold when the model matches reality. The reaction time in RSS compensates for unmodeled delay by adding extra distance. The remaining few centimeters come from discrete-time updates every 0.01 s.

### 6.4 Lead Vehicle Sudden Braking

![Lead vehicle sudden braking](results/lead.png)

Both vehicles travel at 25 m/s when the lead vehicle brakes hard. The ego vehicle keeps accelerating for 0.5 s before braking at $b$. The table shows the minimum remaining gap.

| Initial Gap - RSS Distance [m] | Lead Decel 8 m/s² | Lead Decel 6 m/s² | Lead Decel 4 m/s² |
| ---: | ---: | ---: | ---: |
| -5 | **-5.00** | 8.02 | 31.04 |
| 0 | 0.00 | 13.02 | 36.04 |
| 5 | 5.00 | 18.02 | 41.04 |

The RSS distance is **tightly** sufficient in the worst case—not even 1 m is left over. On the other hand, if the lead vehicle brakes less aggressively, 13–36 m of gap remains. The price of safety is empty road space left unused during normal driving.

| Reaction Time [s] | Speed [m/s] | RSS Distance [m] | Predicted: Maintained Gap $d_{RSS} + v/\alpha$ [m] | Measured [m] | Traffic Flow per Lane [veh/h] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.3 | 10 | 8.1 | 18.1 | 18.1 | 1595 |
| 0.3 | 30 | 46.5 | 76.5 | 76.5 | 1334 |
| 1 | 10 | 19.1 | 29.1 | 29.2 | 1070 |
| 1 | 30 | 77.2 | 107.2 | 107.2 | 967 |

Reducing reaction time from 1 s to 0.3 s increases lane capacity by 1.4–1.5x with the same safety guarantee.

**Summary**: A safety filter's performance is determined not by optimization, but by the definition of $h$. A good $h$ accounts for braking limits and delays upfront.

## 7. Limitations

- **If the worst-case assumption fails, so does the guarantee**: If wet pavement reduces $b$ below 5 m/s², all calculations break down.
- **Longitudinal motion only**: Lateral evasive maneuvers and cut-ins are not covered. RSS defines separate rules for lateral safety.
- **Does not decide when to yield or proceed**: The filter only stops the vehicle. Deciding whether to wait or go first belongs to [Speed Planning](../../03_planning/07_speed_planning/README.en.md).

## 8. Check Your Understanding

1. If the time-headway barrier is increased to 2 s, is it safe at 30 m/s? ($b = 5$)

<details><summary>Answer</summary>

When $\alpha$ is very large, the safe speed limit is $2bT = 20$ m/s, so it is not safe. As speed increases, the required time headway also grows as $v/(2b)$.

</details>

2. If the lead vehicle is faster than the ego vehicle, the RSS distance can become negative. What does the filter do in this case?

<details><summary>Answer</summary>

Since $h$ is large, the filter does nothing. However, because a physical gap cannot be negative, in practice $d_{RSS}$ is clamped at 0 and a minimum standstill margin is added.

</details>

## References

**Papers**

1. A. D. Ames, X. Xu, J. W. Grizzle, P. Tabuada, [Control Barrier Function Based Quadratic Programs for Safety Critical Systems](https://doi.org/10.1109/TAC.2016.2638961), IEEE Transactions on Automatic Control, 2017<br>Original source of Eqs. (3) and (4), using adaptive cruise spacing as a primary example.
2. S. Shalev-Shwartz, S. Shammah, A. Shashua, [On a Formal Model of Safe and Scalable Self-driving Cars](https://arxiv.org/abs/1708.06374), arXiv, 2017<br>The paper introducing RSS, including Eq. (2) and the lateral safety rules.
3. A. D. Ames et al., [Control Barrier Functions: Theory and Applications](https://doi.org/10.23919/ECC.2019.8796030), European Control Conference, 2019<br>A comprehensive overview on choosing barrier functions and handling input constraints.
