<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Safety Filter: CARLA Experiments

> **One-line summary**: Even mathematically proven safety breaks when the vehicle violates the proof's assumptions. At 20 m/s in CARLA, Chapter 02's filter overshoots the wall by 2.8 m. Accounting for brake delay and separating trusted deceleration from available deceleration stops the car 1.2 m short at every speed.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · CBF (Control Barrier Function) · RSS (Responsibility-Sensitive Safety)
>
> **Original document**: [Safety Filter](../../../02_control/07_safety_filter/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/02_control/07_safety_filter/run.py --port 2000` (~1 min). Use `--replot` without a server.

![CARLA view](results/carla.gif)

Driving on the highway (Town04) at 20 m/s toward a stopped truck in the lane. The nominal driver does not brake—only the safety filter intervenes. Left is Chapter 02's filter; right is the fixed filter from this document. Recorded with [film_truck.py](film_truck.py).

## 1. What to Verify

| Original Conclusion | Original Experiment Value | Why It May Change in CARLA |
| --- | --- | --- |
| The stopping-distance barrier stops before the wall at every speed | 0.00 m clearance from 10–25 m/s | The original car braked **instantly and always at 5 m/s²**; this car lags and falls slightly short |
| Ignoring delay $\rho$ encroaches by $v\rho$, while modeling it prevents encroachment | -2.0 m vs. -0.01 m at 20 m/s, 0.1 s | Not only delay, but achieved deceleration differs too |
| RSS distance is exactly sufficient for a hard-braking lead car | 0.00 m clearance | The lead car also fails to stop as assumed |

The filter is designed to wait until the last possible instant, leaving zero margin if any assumption slips.

## 2. Test Conditions

- **Location and vehicle**: Straight highway lane in Town04, Tesla Model 3, control period 0.05 s (originally 0.01 s).
- **Virtual wall**: Driving at 5, 10, 15, and 20 m/s with only the filter braking; three runs per speed. The wall exists only in code so overshoot can be measured cleanly.
- **Real truck**: At 20 m/s, we also drive toward an actual parked truck.
- **Hard-braking lead car**: Both cars start at 20 m/s. The ego driver tries to close in at 23 m/s while the filter holds it back; after 4 s the lead car brakes at 8 m/s². The lead car drives in the adjacent lane so negative gaps can be measured without colliding.
- **Target**: Stop with 1 m of clearance remaining. Negative clearance means a collision.

We call Chapter 02's filter functions untouched and change only three parameters:

| Filter | Delay $\rho$ | Trusted Decel. $b$ | Commandable Decel. |
| --- | ---: | ---: | ---: |
| Chapter 02 as-is | 0 s | 5 m/s² | 5 m/s² |
| + Measured delay | 0.12 s | 5 | 5 |
| + Lower deceleration | 0.12 s | 4 | 4 |
| + Braking margin | 0.12 s | 4 | **8** |

## 3. Predictions

![Distance eaten by brake delay](../../../assets/figures/carla_safety_filter.svg)

**Distance lost to delay and under-braking.** While the brakes lag, the car travels an extra $Dv$; moreover, this car delivers only 94–99% of commanded deceleration ([measurements](../../03_planning/07_speed_planning/README.en.md)). Calling that ratio $\eta$,

$$
\text{overshoot} = Dv + \frac{v^2}{2b}\left(\frac{1}{\eta} - 1\right) \qquad (1)
$$

At 20 m/s, the first term is 0.147 × 20 = 2.9 m, and at $\eta$ = 0.95 the second term is 2.1 m. Supplying delay alone still leaves the second term behind.

**Margin is the gap between trusted deceleration and usable deceleration.** Because the filter re-measures the gap every tick, it can brake harder if it falls short—provided braking authority remains. Trusting $b$ = 5 and capping commands at 5 (or trusting 4 and capping at 4) leaves 0 m/s² in reserve; trusting 4 while allowing up to 8 leaves 4 m/s² of reserve. Set $b$ to what the car can **always** achieve (this car's weakest peak braking is 4.1 m/s² just before stopping).

**Limit on $\alpha$.** To avoid spending the entire barrier margin in a single period $T$, we need $\alpha T \le 1$, i.e., $\alpha \le 20$. We use 10.

> **Predictions**
> 1. Chapter 02's filter travels farther past target as speed grows, crossing the wall above a threshold speed.
> 2. Adding only measured delay suffices at low speeds, but still falls short at high speed.
> 3. Lowering trusted deceleration alone does not help.
> 4. Adding braking margin stops with 1 m clearance at every speed.

Predictions were computed using our [lightweight longitudinal delay/braking model](../../longitudinal.py). An earlier draft of this experiment inflated delay to 0.2 s to mask the braking shortfall; the four filters above were redesigned on the model after seeing that result, then run in CARLA.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Wall

![Safety filter](results/filter.png)

Remaining clearance after stopping [m]. All three CARLA repeats agreed within 1 cm. The original column is from a zero-delay car.

| v [m/s] | Original (Target 0 m) | Ch. 02 As-Is, Pred. | CARLA | + Delay, Pred. | CARLA | + Lower Decel., Pred. | CARLA | + Braking Margin, Pred. | CARLA |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5 | - | 0.44 | 0.71 | 1.02 | 1.22 | 1.03 | 1.22 | 1.03 | 1.22 |
| 10 | 0.00 | -0.09 | 0.09 | 1.02 | 1.21 | 1.03 | 1.22 | 1.03 | 1.22 |
| 15 | 0.00 | -1.14 | **-1.03** | 1.03 | 1.22 | 1.03 | 1.22 | 1.03 | 1.22 |
| 20 | 0.00 | -2.91 | **-2.84** | 0.41 | 0.57 | 0.42 | 0.61 | 1.03 | **1.22** |

- **Prediction 1 holds.** Chapter 02's filter crosses the wall from 15 m/s onward.
- **Prediction 2 holds.** Adding delay avoids hitting the wall, yet at 20 m/s clearance drops to half the target.
- **Prediction 3 holds.** Braking starts earlier, but there is still no extra deceleration left to correct shortfalls.
- **Prediction 4 holds.** Only the final filter stops at the exact same spot across all speeds. Peak commanded deceleration at 20 m/s reached 6.6 m/s², not even using the full 8 m/s².

### 4.2 Stopped Truck

One run each at 20 m/s to confirm the same happens in front of a real object:

| Filter | Pred. (Speed Crossing Gap 0 in Wall Test) | CARLA |
| --- | ---: | --- |
| Chapter 02 as-is | 5.4 m/s | **Crashes** into truck at 5.4 m/s |
| + Braking margin | Never crosses | Stops with 1.21 m clearance |

### 4.3 Hard-Braking Lead Car

| Filter | Gap Just Before Braking [m] | Minimum Gap, Pred. [m] | CARLA [m] |
| --- | ---: | ---: | ---: |
| Chapter 02 as-is | 18.3 | 0.79 | 0.87 |
| + Measured delay | 21.8 | 1.02 | 1.22 |
| + Lower deceleration | 32.1 | 1.03 | 1.22 |
| + Braking margin | 32.1 | 1.03 | 1.09 |

**All four filters prevented collision.** Even Chapter 02's filter—which overshot the wall by 2.8 m—leaves 87 cm here. The filter did not suddenly improve; the scenario is simply less harsh.

## 5. Why Things Changed

**Wall.** The proof wasn't wrong—its assumptions were. Comparing the four filters in order isolates each missing piece: adding delay recovers 3.4 m at 20 m/s, and adding braking margin recovers the remaining 0.65 m.

In Chapter 02, a single `Limits.brake` played both roles (trusted vs. commandable braking). Passing them separately is the entire fix:

```python
barrier = rss_barrier(delay, Limits(brake=4.0))(gap - STANDSTILL, v, v_lead)   # trusted decel.
command = safe_command(wanted, barrier, ALPHA, Limits(brake=8.0))              # commandable decel.
```

**Lead car.** Two errors cancel: the lead car is the exact same model, with the same brake lag and shortfall. Moreover, RSS assumes the lead car sustains 8 m/s² to a full stop, whereas this car's brakes weaken as speed drops.

**Margin is paid for in following distance.** The final filter keeps 32 m at 20 m/s (1.6 s headway), vs. 0.9 s for Chapter 02's filter—still shorter than the classic 2-second rule taught to human drivers.

CARLA consistently stopping ~20 cm shorter than our model appears to be a low-speed artifact: below 1 m/s, CARLA stops faster under braking than our model predicts.

## 6. Limitations

- **Exact gap assumed**: We did not include position errors seen in [tracking](../../06_prediction/01_imm/README.en.md). Being off by 2 m makes a 1 m buffer meaningless.
- **Dry flat road**: Wet pavement or downhill grades reduce $b$ further. If peak braking drops to 3.5 m/s², even the final filter overshoots by ~7 m at 20 m/s (calculated via 400/2 × (1/3.5 - 1/4), not experimentally tested).
- **Unrealistically grippy tires**: CARLA's default car [cannot test wheel lockup](../../00_vehicle_measurement/README.en.md#63-limits-and-pedals).
- **One to three runs per condition**: Making real safety claims demands far more repetitions and harsher scenarios.
