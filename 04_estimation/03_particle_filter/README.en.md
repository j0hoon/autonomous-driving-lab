<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Particle Filter

> **One-line summary**: Scatter thousands of candidate poses, duplicate the ones that match the measurements, and eliminate the ones that do not.
>
> **Terminology**: Particle Filter — a *particle* represents a single candidate state.
>
> **Abbreviations**: NEES (Normalized Estimation Error Squared) · ESKF (Error-State Kalman Filter) · CARLA (Car Learning to Act, a driving simulator)
>
> **Prerequisites**: [EKF and UKF](../02_ekf_ukf/README.en.md) · **Run**: `pip install -e .` from the repo root, then `python 04_estimation/03_particle_filter/run.py` (~1 min)
>
> **Interactive demo**: [In-browser interactive viewer](https://j0hoon.github.io/autonomous-driving-lab/particle_filter/?lang=en)
>
> **CARLA experiment**: [The same experiments with a CARLA car on CARLA roads (Korean)](../../08_carla/04_estimation/03_particle_filter/README.md)

![Particle filter](../../assets/figures/particle_filter.svg)

## 1. Intuition

Kalman-family filters can only say "roughly here, with about this much uncertainty." They cannot say "either here or over there." A vehicle that has just started up does not know where it is, and it may not be able to distinguish between two similar-looking places.

A particle filter makes no assumptions about the shape of the distribution. It scatters candidate poses as points and represents probability by the density of those points. It can represent any distribution shape, but it requires many points.

The key questions are: **how many points are needed, and how does it fail when there are too few?**

![Animated example](results/animation.gif)

During 4 seconds of straight driving, one cluster of particles remains at the true pose and another at its mirror image. The mean (green) points to empty space where neither cluster is. Once the vehicle turns left, the mirror image disappears.

## 2. Problem Definition

- **Input**: Travel distance and rotation, range to landmarks (no bearing)
- **Output**: Distribution of vehicle pose $(x, y, \theta)$
- **Assumptions**: The map and landmark positions are known, and the vehicle is within a 60 m × 40 m area

| Symbol | Meaning |
| --- | --- |
| $x^{(i)}, w^{(i)}$ | Pose and weight of the $i$-th particle |
| $N$ | Number of particles |
| $N_{eff}$ | Effective number of particles |
| $\sigma_r$ | Range measurement noise (0.5 m) |
| $p$ | Probability that a single particle lands near the true pose |
| $\eta$ | Probability that a measurement is an outlier |

## 3. Mathematical Derivation

**Step 1. Propagate.** Apply the motion model to each particle with independent noise.

$$
x_k^{(i)} \sim p(x_k \mid x_{k-1}^{(i)}, u_k) \qquad (1)
$$

**Step 2. Weight.** By Bayes' rule, the posterior is the product of the prior and the likelihood. Since the prior is already encoded in the density of the particles, we only multiply by the likelihood.

$$
w_k^{(i)} \propto w_{k-1}^{(i)} \cdot p(z_k \mid x_k^{(i)}) \qquad (2)
$$

**Step 3. Resample.** Repeated multiplication leaves only a few particles with non-negligible weight. The number of particles carrying meaningful weight is measured by:

$$
N_{eff} = \frac{1}{\sum_i (w^{(i)})^2} \qquad (3)
$$

This equals $N$ when all weights are equal, and 1 when a single particle takes all the weight. When $N_{eff}$ drops below $N/2$, particles are resampled in proportion to their weights and all weights are reset to be equal.

**Step 4. Model outliers.** Range sensors occasionally return bogus values. We express this by saying any value can appear with probability $\eta$.

$$
p(z \mid x) = (1 - \eta) \mathcal{N}(z; h(x), \sigma_r^2) + \frac{\eta}{z_{max}} \qquad (4)
$$

This cannot be used in a Kalman filter because it is non-Gaussian. Here, it only takes changing a single line.

## 4. Analysis and Predictions

**Mirror ambiguity.** When there are only two landmarks and only range is measured, positions symmetric across the line connecting the two landmarks are indistinguishable. While driving straight, the mirrored vehicle also drives straight in the exact same way. However, when the real vehicle turns left, the mirrored vehicle would have to turn right. Since rotation is known from the sensor, the ambiguity is resolved here.

**Required number of particles.** When $N$ particles are scattered uniformly at the start, the probability that at least one lands near the true pose is:

$$
P = 1 - (1 - p)^N \qquad (5)
$$

If the particles act independently, this becomes the success rate. Because $p$ is inversely proportional to the area of the space, doubling the area requires twice as many particles.

**Outliers.** Under a Gaussian distribution, the likelihood of a measurement $10\sigma$ away is $e^{-50}$. A single outlier wipes out every particle near the true pose. Eq. (4) has a floor of $\eta/z_{max}$, preventing this from happening.

> **Predictions**
> 1. Particles remain in two clusters while driving straight, and the mirror image vanishes once the vehicle turns.
> 2. The success rate grows with the number of particles according to Eq. (5).
> 3. A Gaussian likelihood collapses even with a small fraction of outliers, whereas a mixture likelihood holds up.

## 5. Implementation

The update step in [particle_filter.py](particle_filter.py) is as follows:

```python
log_hit = -0.5 * errors**2 - np.log(range_std * np.sqrt(2.0 * np.pi))
if outlier_rate > 0.0:
    log_hit = np.logaddexp(np.log(1.0 - outlier_rate) + log_hit,
                           np.log(outlier_rate / max_range))             # Eq. (4)
log_weights = np.log(self.weights + 1e-300) + log_hit.sum(axis=1)        # Eq. (2)
weights = np.exp(log_weights - log_weights.max())
```

Log-likelihoods are summed and shifted by subtracting the maximum before exponentiating. Multiplying directly would cause values like $e^{-800}$ to underflow to 0, wiping out all weights.

For resampling, instead of drawing $N$ random numbers, a single random offset is drawn and particles are selected at uniform intervals. This reduces the chance of equally weighted particles being lost due to bad luck.

## 6. Experiments

**Conditions**: 3 m/s, measurements every 0.5 s. Full tables are in [results/tables.md](results/tables.md).

### 6.1 Mirror Ambiguity

![Mirror ambiguity](results/mirror.png)

2 landmarks, 100,000 particles, 30 trials. Values show the average weight located on the mirror-image side.

| Trajectory | 4 s | 6 s | 8 s |
| --- | ---: | ---: | ---: |
| Straight | 0.41 | 0.39 | 0.40 |
| Left turn after 4 s | 0.41 | 0.04 | 0.00 |

Prediction 1 holds. **Information was gained from motion alone, without adding sensors.**

At first, we used only 5,000 particles, and a mirror-image weight of 0.40 remained even after turning. Because very few particles survived the first measurement, there appear to have been cases where the entire true cluster was wiped out before the turn. When particles are too few, the filter does not report uncertainty—it **becomes confident in the wrong answer.**

### 6.2 How Many Particles Are Needed?

![Particle count](results/count.png)

3 landmarks, 10 s drive from an unknown initial pose, 200 trials. A trial counts as a success if the mean error over the last 2 s is under 1.5 m. $p$ was fitted from the $N = 200$ result.

| Particles | Predicted | Measured |
| ---: | ---: | ---: |
| 200 | (baseline) | 0.10 |
| 400 | 0.20 | 0.15 |
| 800 | 0.36 | 0.24 |
| 1600 | 0.59 | 0.40 |
| 3200 | 0.83 | 0.58 |
| 6400 | 0.97 | 0.76 |

**Prediction 2 failed.** The success rate increases with more particles, but much more slowly than Eq. (5) predicts.

Suspecting that $p$ might vary by starting position, we re-tested 20 trials at each of 25 starting locations. The variance in success rate across starting locations was 0.006, smaller than the 0.012 expected from random chance alone. Thus, this explanation does not hold.

The remaining suspect is the independence assumption. Even if a particle lands near the true pose, it can be crowded out and lost during resampling by another cluster. However, this was not tested directly.

### 6.3 Outliers

![Outliers](results/outliers.png)

Starting with a rough initial pose estimate, 1,000 particles, 50 trials. The mixture likelihood used $\eta = 0.1$ regardless of the true outlier rate. A failure is defined as a mean error exceeding 3 m over the last 2.5 s.

| Outlier Rate | Likelihood | Median Error [m] | Median NEES | Failure Rate |
| ---: | --- | ---: | ---: | ---: |
| 0% | Gaussian | 0.20 | 0.93 | 0% |
| 0% | Mixture | 0.21 | 0.92 | 0% |
| 5% | Gaussian | 1.08 | 188 | 2% |
| 5% | Mixture | 0.22 | 0.97 | 0% |
| 20% | Gaussian | 2.69 | 16036 | 38% |
| 20% | Mixture | 0.24 | 1.01 | 0% |

Prediction 3 holds. Even with 20% outliers, the error of the mixture likelihood only rose from 0.20 m to 0.24 m. The penalty when there are no outliers is 0.01 m.

For a consistent 2D position estimate, the median NEES is 1.39. The mixture likelihood stays around 1, meaning it is slightly conservative about its error. The Gaussian likelihood becomes massively overconfident when it encounters outliers.

**Takeaway**: The real strength of a particle filter lies less in the number of particles and more in **its ability to express the likelihood faithfully**.

## 7. Limitations

- **Curse of dimensionality**: Even a 3D pose required thousands of particles. In 15 dimensions including velocity and sensor biases, an [ESKF](../04_eskf/README.en.md) is used instead.
- **Loss of diversity**: Every resampling step reduces the variety of particles. Since a discarded hypothesis never comes back, practical implementations inject a small fraction of random particles.
- **Sharper sensors can hurt**: As the sensor becomes more precise, the likelihood narrows and fewer particles match it. Sometimes $\sigma_r$ is intentionally inflated.

## 8. Check Your Understanding

1. In Section 6.1, if we increase the number of landmarks to 3 but place all three on a single straight line, does the mirror ambiguity disappear?

<details><summary>Answer</summary>

No. All landmarks lie on the axis of symmetry, so the distances to the mirror pose remain identical as well. At least one landmark must lie off the line.

</details>

2. Why not resample at every step?

<details><summary>Answer</summary>

Resampling when weights are nearly uniform still eliminates some particles by chance. No information is gained, and diversity is lost. That is why resampling is only triggered when $N_{eff}$ drops low enough.

</details>

## References

**Papers**

1. N. J. Gordon, D. J. Salmond, A. F. M. Smith, [Novel Approach to Nonlinear/Non-Gaussian Bayesian State Estimation](https://doi.org/10.1049/ip-f-2.1993.0015), IEE Proceedings F, 1993<br>The original paper introducing the particle filter with resampling.
2. S. Thrun, D. Fox, W. Burgard, F. Dellaert, [Robust Monte Carlo Localization for Mobile Robots](https://doi.org/10.1016/S0004-3702%2801%2900069-8), Artificial Intelligence, 2001 ([open-access PDF](http://robots.stanford.edu/papers/thrun.robust-mcl.pdf))<br>Failure modes in robot localization and practical remedies.
3. R. Douc, O. Cappé, E. Moulines, [Comparison of Resampling Schemes for Particle Filtering](https://doi.org/10.1109/ISPA.2005.195385), ISPA, 2005 ([open-access PDF](https://arxiv.org/abs/cs/0507025))<br>Variance comparison across resampling strategies.

**Further Reading**

- F. Dellaert, D. Fox, W. Burgard, S. Thrun, *Monte Carlo Localization for Mobile Robots*, ICRA, 1999
- Particle Filter example in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
