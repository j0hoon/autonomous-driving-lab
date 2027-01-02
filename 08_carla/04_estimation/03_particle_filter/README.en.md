<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Particle Filter: CARLA Experiments

> **One-line summary**: Using only poles seen by CARLA LiDAR, we localize a car across all of Town01. Just as in the original experiment, the mirror image vanishes upon turning, and disappears from the start when all poles are used. However, even with 12800 particles the original filter succeeds only 62% of the time and is overconfidently wrong 37% of the time, because particles near the true pose die out during resampling. Tempering the likelihood to the 0.1 power raises success to 84% and drops false confidence to 0%.
>
> **Abbreviations**: CARLA (Car Learning to Act, an autonomous driving simulator) · EKF (Extended Kalman Filter) · UKF (Unscented Kalman Filter) · LiDAR (Light Detection and Ranging) · NEES (Normalized Estimation Error Squared)
>
> **Original document**: [Particle Filter](../../../04_estimation/03_particle_filter/README.en.md) · **Run**: Start the CARLA 0.9.16 server and run `python 08_carla/04_estimation/03_particle_filter/run.py --port 2000`. Use `--replot` without a server (~6 min)

![CARLA view](results/carla.gif)

The orange circle is the car's true position; blue dots are particles. The car starts without knowing which lane in the city it is on. Recorded with [film_search.py](film_search.py).

## 1. What to Verify

| Original conclusion | Original experiment value | Why it may differ in CARLA |
| --- | --- | --- |
| Using ranges to 2 landmarks leaves a mirror image that vanishes on turning | Straight 0.40; 4 s after turn 0.00 | Both motion and measurements come from a real car and LiDAR |
| Success rate grows slower than Eq. (5) predicts (reason unverified) | At 6400 particles: predicted 0.97, measured 0.76 | Must search the entire city, with many look-alike streets |
| Gaussian likelihood fails on outliers while mixture likelihood holds up | Failure rate 38% vs. 0% at 20% outliers | Outliers are real unmapped objects, not random values |

## 2. Test Conditions

- **Location**: Town01. Six drives—once in each direction along three parallel streets with similar geometry and streetlight spacing
- **Vehicle and sensors**: Tesla Model 3 at 5 m/s, with 30 pedestrians walking along sidewalks. LiDAR and pole detection match [EKF and UKF](../02_ekf_ukf/README.en.md#2-test-conditions)
- **Map**: Positions of 146 poles and road lanes. Out of 54399 pole-like LiDAR detections, **79% are not in the map**
- **Filter**: Calls the [original code](../../../04_estimation/03_particle_filter/particle_filter.py). Updates every 0.5 s with the same parameters such as 0.5 m range noise
- **Difference from the original**: Original landmarks had known IDs. LiDAR detects poles without knowing which pole is which, so we replace the measurement model with Eq. (1). Only the mirror-image test uses the original model directly
- **Initial particle distribution**: A rectangular patch around the road for the mirror-image test; **all lanes across the entire city** for the particle-count test

## 3. Predictions

**Anonymous poles.** Transform each detection $z_j$ into the map frame using a particle's pose and measure the distance $d_j$ to the nearest mapped pole. With probability $\eta$ the detection is an unmapped object, uniformly distributed inside the LiDAR's range disk of radius $r_{max}$:

$$
p(z_j \mid x) = \frac{1 - \eta}{2\pi\sigma_r^2} \exp\left(-\frac{d_j^2}{2\sigma_r^2}\right) + \frac{\eta}{\pi r_{max}^2} \qquad (1)
$$

This extends original Eq. (4) from scalar range to 2D position. We plug in the measured outlier fraction $\eta = 0.79$.

> **Predictions**
> 1. The mirror image retains roughly half the weight while driving straight and vanishes on turning. Using all visible poles eliminates it from the start because the two rows are asymmetric.
> 2. As in the original, success rate rises more slowly than Eq. (5).
> 3. Even with 77% unmapped objects, Eq. (1) holds up while a pure Gaussian likelihood collapses.

## 4. Results

Full tables are in [results/tables.md](results/tables.md).

### 4.1 Mirror Image

![Mirror image](results/mirror.png)

Using only ranges to two streetlights. 100k particles, 20 trials; values are mean weight on the mirror-image side.

| Drive | Measurements used | Orig: 4 s / 6 s / 8 s | CARLA: 2 s | 4 s | 6 s | 8 s |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Straight | 2 streetlights | 0.41 / 0.39 / 0.40 | 0.52 | 0.45 | 0.47 | 0.47 |
| Turn after 4 s | 2 streetlights | 0.41 / 0.04 / 0.00 | 0.43 | 0.53 | 0.00 | 0.00 |
| Straight | All visible poles | - | 0.00 | 0.00 | 0.00 | 0.00 |

**Prediction 1 holds.** The car runs 7.1 m from the line joining the two streetlights, and the mirror image runs on the opposite side. Turning breaks the symmetry.

### 4.2 How Many Particles Are Needed?

![Particle count](results/count.png)

240 trials per setting from varied starting points, 10 s drives. Success criteria match the original. A run whose error exceeds 10 m while particles cluster within 5 m is counted as **confidently wrong**. Whereas original $p$ was fit at $N = 200$, here successes are rarer so we fit at $N = 400$.

| Particles | Orig: pred / meas | Eq. (5) pred | CARLA: success | Initially had particle near truth | Fraction of those surviving | Confidently wrong |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 400 | 0.20 / 0.15 | 0.11 | 0.11 | 0.16 | 0.56 | 0.88 |
| 800 | 0.36 / 0.24 | 0.20 | 0.17 | 0.26 | 0.62 | 0.82 |
| 1600 | 0.59 / 0.40 | 0.37 | 0.27 | 0.45 | 0.59 | 0.71 |
| 3200 | 0.83 / 0.58 | 0.60 | 0.34 | 0.75 | 0.45 | 0.64 |
| 6400 | 0.97 / 0.76 | 0.84 | 0.48 | 0.91 | 0.53 | 0.48 |
| 12800 | - | 0.97 | 0.62 | 1.00 | 0.63 | 0.37 |

**Prediction 2 holds**, and reveals the reason left unverified in the original document. The fifth column follows Eq. (5) closely—**the formula accurately predicts whether a particle starts near the truth.** Yet nearly half of those particles die within 10 s. At 12800 particles, there is almost always a particle near the true pose, yet only 62% succeed.

A failed filter does not say "I don't know." It collapses onto a look-alike street and becomes certain of the wrong answer.

### 4.3 Unmapped Objects

Starting with a rough prior pose. 1000 particles, 60 trials. Outlier fraction was varied by dropping a subset of unmapped detections.

| Outlier fraction | Likelihood | Median error [m] | Median NEES (consistent = 1.39) | Failure rate |
| ---: | --- | ---: | ---: | ---: |
| Orig 20% | Gaussian | 2.69 | 16036 | 38% |
| Orig 20% | Mixture, 0.1 | 0.24 | 1.01 | 0% |
| 0% | Gaussian | 0.07 | 0.54 | 0% |
| 27% | Gaussian | 1.73 | > 100k | 33% |
| 58% | Gaussian | 3.60 | > 100k | 75% |
| 77% | Gaussian | 5.15 | > 100k | 90% |
| 77% | Mixture, 0.1 | 0.09 | 1.14 | 0% |
| 77% | Mixture, measured 0.79 | 0.07 | 0.77 | 0% |

**Prediction 3 holds.** Even when three-quarters of detections are unmapped, mixture likelihood keeps median error at 0.07 m—and even mis-specifying the rate at 0.1 gives 0.09 m.

## 5. Why It Changed

We suspected **an overly sharp likelihood** kills particles near the true pose. Each scan uses ~25 detections on average and multiplies all their probabilities—and repeats the same poles on the next scan. With 0.5 m noise, being just 1 m off drops weight by about $e^{-2} \approx 1/7$ per pole. We tested two remedies:

**Inflating measurement noise.** Suggested in Section 7 of the original document and predicted to help. **This prediction was wrong.**

**Tempering the likelihood.** Treat $n$ detections as providing only $\beta n$ independent pieces of evidence:

$$
w \leftarrow w \prod_{j} p(z_j \mid x)^{\beta}, \qquad 0 < \beta \leq 1 \qquad (2)
$$

Same starting points as Section 4.2, 6400 particles, 240 trials:

| Specified noise [m] | $\beta$ | Success rate | Survival near truth | Confidently wrong | Error when successful [m] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5 | 1 (original) | 0.48 | 0.53 | 0.48 | 0.10 |
| 1 | 1 | 0.35 | 0.37 | 0.65 | 0.16 |
| 2 | 1 | 0.19 | 0.20 | 0.79 | 0.72 |
| 0.5 | 0.3 | 0.70 | 0.77 | 0.19 | 0.11 |
| 0.5 | 0.1 | **0.71** | **0.89** | **0.02** | 0.14 |

Softening the likelihood lets true-pose particles survive and raises success accordingly, confirming particle depletion as the cause. Why inflating noise actually hurts was not investigated.

Because $\beta = 0.1$ was chosen from $\{1, 0.3, 0.1\}$ based on the table above, we re-evaluated on **new starting points and new random seeds**:

| Particles | Success (original, Sec. 4.2) | Success ($\beta = 0.1$) | Survival rate | Confidently wrong |
| ---: | ---: | ---: | ---: | ---: |
| 1600 | 0.27 | 0.38 | 0.83 | 0.13 |
| 3200 | 0.34 | 0.55 | 0.86 | 0.05 |
| 6400 | 0.48 | 0.75 | 0.92 | 0.01 |
| 12800 | 0.62 | 0.84 | 0.98 | 0.00 |

The biggest change is not success rate but the last column: when the tempered filter fails to localize, it **still admits uncertainty**. An uncertain filter can simply keep driving, whereas a confidently wrong filter cannot recover on its own.

![City-wide search](results/search.png)

Example with 50k particles: after 3 s, only the single correct street remains among the parallel roads.

**Takeaway**: Just as important as adding more particles is **not trusting evidence more strongly than it truly warrants**.

## 6. Limitations

- **$\beta$ was not derived analytically**: It was picked among three candidates and may need retuning if pole density or city layout changes.
- **New starting points come from the same six drives**: Not tested in another city.
- **No motion noise added**: The filter receives ground-truth inter-scan displacement and rotation from the simulator.
- **Assumes the car is on a lane**: Starting in a parking lot or on a sidewalk will fail.
- **Perfect map**: Map and test use the same city at the same time, with no missing streetlights.
