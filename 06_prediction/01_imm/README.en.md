<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IMM Tracking and Short-Term Prediction

> **Summary**: Keep one filter per motion model and trust the filter that matches the measurements best.
>
> **Full Name**: IMM = Interacting Multiple Model
>
> **Abbreviations**: RMSE (Root Mean Square Error) · NEES (Normalized Estimation Error Squared) · IDM (Intelligent Driver Model) · MOBIL (Minimizing Overall Braking Induced by Lane changes) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [Kalman Filter](../../04_estimation/01_kalman_filter/README.en.md) · **Run**: From the repository root, run `pip install -e .` then `python 06_prediction/01_imm/run.py`
>
> **Try It Yourself**: [Interactive browser viewer](https://j0hoon.github.io/autonomous-driving-lab/imm/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/06_prediction/01_imm/README.md)

![One step of IMM](../../assets/figures/imm_cycle.svg)

## 1. Intuition

The filters in Chapter 04 estimated the ego vehicle's pose. For the ego vehicle, we can directly measure the steering wheel and wheel speeds. For other vehicles, we cannot. All we observe is a noisy position, without knowing what the driver intends to do.

Assuming the vehicle drives straight works very well while it goes straight, and fails badly as soon as it starts turning. Allowing any arbitrary motion instead causes jitter even on straight roads. IMM does not pick just one. **It runs filters for straight driving, left turns, and right turns simultaneously**, and scores their probabilities based on how accurately each explains the measurements.

This probability also reflects the other driver's intent. That raises two questions: **how quickly can it recognize a turn, and how many seconds ahead can it predict from that?**

![Animated example](results/animation.gif)

The gray line is the 2-second lookahead from a filter that only knows straight driving, and the blue line is from IMM. Once the vehicle starts turning, the probabilities in the bar chart shift and the blue line curves along with it.

## 2. Problem Formulation

- **Input**: Position of the other vehicle arriving every 0.1 s (noise 0.4 m)
- **Output**: Position and velocity, probability of each motion, future position several seconds ahead
- **Assumptions**: Candidate turn rates are known in advance. Which vehicle each measurement belongs to is also known

| Symbol | Meaning | Value |
| --- | --- | --- |
| $x$ | State: 2 positions and 2 velocities | |
| $F_j$ | Motion of model $j$. Turn rates 0, 0.4, -0.4 rad/s | |
| $\mu_j$ | Probability of model $j$ | |
| $p_{ij}$ | Probability of transitioning from model $i$ to $j$ in one step | Sum of transition probabilities 0.02 |
| $z$ | Measured position | |
| $S_j$ | Measurement covariance predicted by model $j$ | |
| $T$ | Time step | 0.1 s |

## 3. Mathematical Derivation

**Step 1. Build a linear model for each motion.** If the turn rate $\omega$ is treated as known, circular motion is also linear.

$$
F = \begin{bmatrix} 1 & 0 & \frac{\sin\omega T}{\omega} & -\frac{1-\cos\omega T}{\omega} \\
0 & 1 & \frac{1-\cos\omega T}{\omega} & \frac{\sin\omega T}{\omega} \\
0 & 0 & \cos\omega T & -\sin\omega T \\
0 & 0 & \sin\omega T & \cos\omega T \end{bmatrix} \qquad (1)
$$

**Step 2. Mix.** If the vehicle is turning now, it may have been going straight just a moment ago. Filter $j$ therefore starts from a mixed state weighted by the probabilities of "given that it is in mode $j$ now, what mode was it in previously?"

$$
c_j = \sum_i p_{ij}\mu_i, \qquad \mu_{i|j} = \frac{p_{ij}\mu_i}{c_j}, \qquad \bar{x}_j = \sum_i \mu_{i|j} x_i \qquad (2)
$$

The covariance is mixed by adding the spread between the means to each individual covariance.

**Step 3. Filter separately and score.** Each filter runs one Kalman filter step. The smaller the innovation $\nu_j$ between prediction and measurement, the higher its probability becomes.

$$
\mu_j \propto c_j \frac{1}{\sqrt{|S_j|}} \exp\left(-\frac{1}{2}\nu_j^T S_j^{-1}\nu_j\right) \qquad (3)
$$

**Step 4. Combine.** The state estimate is the probability-weighted mean, and the prediction is the weighted mean of each model's position propagated forward using Eq. (1).

$$
\hat{x} = \sum_j \mu_j x_j \qquad (4)
$$

Step 2, where the filters mix with each other, is the "Interacting" in the name. Without this step, during a long straight stretch the turning filters drift far away from reality, making them unusable once a turn actually begins.

## 4. Analysis and Predictions

**A straight-line filter consistently lags behind during a turn.** There is a continuous lateral acceleration $a = v\omega$ that the model does not account for. For a filter with steady-state gains $\alpha, \beta$ (Eq. (6) in [Kalman Filter](../../04_estimation/01_kalman_filter/README.en.md)), the steady-state lag is

$$
e = \frac{(1 - \alpha)T^2 a}{\beta} \qquad (5)
$$

Increasing the assumed process noise reduces this lag, but increases the jitter $\sigma_z\sqrt{\alpha}$ during straight driving.

**Detection time is the time required for evidence to accumulate.** After $t$ seconds from the start of a turn, the straight model's prediction drifts off by $at^2/2$. Summing the exponent in Eq. (3) up to $t$ yields a log-likelihood difference between the two models of $a^2t^5/(40TS)$. The moment this surpasses the initial prior disadvantage $\ln(1/p)$, the weights flip.

$$
t^\ast = \left(\frac{40 T S \ln(1/p)}{a^2}\right)^{1/5} \qquad (6)
$$

Here $p$ is the probability of switching from straight to a left turn. Because of the **fifth root**, it is insensitive to almost any choice of $p$.

> **Predictions**
> 1. No noise setting lets a single straight-line filter perform well in both straight driving and turning.
> 2. A 0.4 rad/s turn is recognized in roughly 0.7–0.9 s. Even reducing the transition probability by a factor of 10,000 delays detection by only about 0.2 s.
> 3. IMM's prediction assumes "the current motion continues." It fits a continuously turning vehicle, but for a lane-changing vehicle it performs worse than assuming straight motion.

## 5. Implementation

This is the mixing and scoring step inside `step` in [imm.py](imm.py).

```python
expected = self.weights @ self.stay                                     # c_j in Eq. (2)
mixing = self.stay * self.weights[:, None] / expected
mean = mixing.T @ self.x
...
likelihood[j] = -0.5 * (gap @ np.linalg.solve(S, gap) + np.log(np.linalg.det(S)))
...
weights = expected * np.exp(likelihood - likelihood.max())              # Eq. (3)
self.weights = weights / weights.sum()
```

Subtracting the maximum value first is for numerical stability. If all three models miss badly, all exponentials underflow to 0 and cause division by zero.

## 6. Experiments

**Setup**: 10 m/s, 0.4 rad/s turn (lateral acceleration 4 m/s²). Full tables are in [results/tables.md](results/tables.md).

### 6.1 One Value Is Not Enough

Observing a vehicle turning gently and continuously (0.05 rad/s) with a straight-line filter.

| Assumed accel. noise [m/s²] | Predicted: turn lag [m] | Measured [m] | Straight jitter [m] |
| ---: | ---: | ---: | ---: |
| 0.3 | 0.627 | 0.627 | 0.136 |
| 1 | 0.179 | 0.179 | 0.179 |
| 4 | 0.040 | 0.040 | 0.240 |

Eq. (5) holds exactly. Reducing one side increases the other.

![Accuracy](results/accuracy.png)

We repeated 6 s straight, 4 s turning, and 6 s straight 200 times. Errors exclude the initial adaptation segment.

| Filter | Straight RMSE [m] | Turn RMSE [m] | Straight NEES | Turn NEES |
| --- | ---: | ---: | ---: | ---: |
| Straight model, small noise | 0.174 | 3.434 | 2.1 | **2343** |
| Straight model, large noise | 0.301 | 0.441 | 2.1 | 6.3 |
| IMM | 0.201 | **0.243** | 1.9 | 2.6 |

Prediction 1 holds. IMM is close to the calm filter on straights and beats both in turns. Since the state has 4 dimensions, a well-calibrated filter has an NEES of 4. The low-noise straight filter misses by 3.4 m during turns while remaining overly confident. There is a trade-off: in the plot, IMM's error briefly spikes at the start and end of each turn.

### 6.2 How Fast Does It Recognize a Turn?

![Detection time](results/delay.png)

| Per-step switch probability | Predicted [s] | Measured mean [s] | Std. dev. [s] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.67 | 0.58 | 0.22 |
| 0.01 | 0.75 | 0.79 | 0.11 |
| 0.001 | 0.81 | 0.86 | 0.09 |
| 0.00001 | 0.89 | 0.98 | 0.08 |

Prediction 2 holds. Lowering the probability by 10,000x increased the delay by 0.4 s. That is larger than the predicted 0.2 s, yet still small. Looking faster at a probability of 0.1 is not a good thing: even a random measurement jump to the left triggers a turn detection, so false alarms are mixed into the early detections. That is why the standard deviation is twice as large.

A delay near 1 s is difficult to reduce. In that time, the other vehicle travels 10 m. This is why safety distance must include the time needed to recognize the other vehicle's intent.

### 6.3 How Many Seconds Ahead Can It Predict?

| Scenario | Filter | 1 s ahead [m] | 2 s ahead [m] | 3 s ahead [m] |
| --- | --- | ---: | ---: | ---: |
| Continuously turning vehicle | Straight model, small noise | 11.79 | 22.75 | 36.32 |
| Continuously turning vehicle | Straight model, large noise | 3.94 | 11.29 | 22.02 |
| Continuously turning vehicle | IMM | **0.52** | **1.31** | **2.47** |
| Lane-changing vehicle | Straight model, small noise | 2.28 | 2.38 | **2.13** |
| Lane-changing vehicle | Straight model, large noise | **1.16** | **1.79** | 2.74 |
| Lane-changing vehicle | IMM | 2.11 | 5.73 | 11.12 |

Prediction 3 holds. For a continuously turning vehicle, IMM predicts 3 s ahead within 2.5 m. For a lane-changing vehicle, the opposite occurs: seeing a brief turn of the steering wheel, it predicts the vehicle will keep turning and misses by 11 m. The most sluggish filter predicts best.

**Takeaway**: IMM answers "what is it doing right now?" "What will it do next?" is a different question, and beyond 1 s one must consider the lanes and surrounding vehicles together.

## 7. Limitations

- **Cannot handle unseen motions**: If the turn rate differs from the candidates, the prediction diverges. You can try changing it to 0.15 in the viewer.
- **Does not know the road**: This is why it failed on lane changes. One must assume the other vehicle follows its lane, or incorporate driver rules such as [IDM and MOBIL](../02_idm_mobil/README.en.md). The former approach is used in [Full-Stack Integrated Driving](../../07_integration/01_full_stack/README.en.md).
- **Single-vehicle assumption**: With multiple vehicles, one must first decide which measurement belongs to which vehicle.

## 8. Check Your Understanding

1. If the measurement noise is doubled, roughly by what factor does the turn detection time increase?

<details><summary>Answer</summary>

Since $S$ becomes nearly 4 times larger, by Eq. (6) the detection time increases by a factor of $4^{1/5} \approx 1.32$.

</details>

2. What happens if the switching probability is set to 0?

<details><summary>Answer</summary>

The mixing step disappears and the three filters run independently. After driving straight for a long time, the turning filters' weights underflow to negligible values and their states drift far from reality. Even when a turn begins, they cannot recover.

</details>

## References

**Papers**

1. H. A. P. Blom, Y. Bar-Shalom, [The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients](https://doi.org/10.1109/9.1299), IEEE Transactions on Automatic Control, 1988<br>The original IMM paper, which proposed the mixing step in Eq. (2).
2. N. Kaempchen, K. Weiss, M. Schaefer, K. C. J. Dietmayer, [IMM Object Tracking for High Dynamic Driving Maneuvers](https://doi.org/10.1109/IVS.2004.1336491), IEEE Intelligent Vehicles Symposium, 2004<br>An application to tracking a leading vehicle performing aggressive maneuvers.
3. E. Mazor, A. Averbuch, Y. Bar-Shalom, J. Dayan, [Interacting Multiple Model Methods in Target Tracking: A Survey](https://doi.org/10.1109/7.640267), IEEE Transactions on Aerospace and Electronic Systems, 1998<br>A survey covering model selection methods and IMM variants.
