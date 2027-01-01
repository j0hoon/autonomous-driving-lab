import numpy as np

from adlab.vehicle import wrap_angle


def effective_count(weights):
    return 1.0 / np.sum(weights**2)


def systematic_resample(weights, rng):
    """Pick indices with one random offset and evenly spaced pointers."""
    pointers = (rng.random() + np.arange(len(weights))) / len(weights)
    return np.minimum(np.searchsorted(np.cumsum(weights), pointers), len(weights) - 1)


class ParticleFilter:
    """Localization from ranges to landmarks, without knowing the initial pose."""

    def __init__(self, count, low, high, rng, resample_ratio=0.5):
        self.rng, self.resample_ratio = rng, resample_ratio
        self.particles = rng.uniform(low, high, (count, 3))
        self.weights = np.full(count, 1.0 / count)

    def predict(self, distance, turn, distance_std, turn_std):
        count = len(self.particles)
        distance = distance + self.rng.normal(0.0, distance_std, count)
        turn = turn + self.rng.normal(0.0, turn_std, count)
        middle = self.particles[:, 2] + turn / 2.0
        self.particles[:, 0] += distance * np.cos(middle)
        self.particles[:, 1] += distance * np.sin(middle)
        self.particles[:, 2] += turn

    def update(self, ranges, landmarks, range_std, outlier_rate=0.0, max_range=100.0):
        """Weight by the likelihood; outlier_rate mixes in a uniform reading."""
        gaps = self.particles[:, None, :2] - landmarks
        errors = (ranges - np.hypot(gaps[..., 0], gaps[..., 1])) / range_std
        log_hit = -0.5 * errors**2 - np.log(range_std * np.sqrt(2.0 * np.pi))
        if outlier_rate > 0.0:
            log_hit = np.logaddexp(np.log(1.0 - outlier_rate) + log_hit, np.log(outlier_rate / max_range))
        log_weights = np.log(self.weights + 1e-300) + log_hit.sum(axis=1)
        weights = np.exp(log_weights - log_weights.max())
        self.weights = weights / weights.sum()
        if effective_count(self.weights) < self.resample_ratio * len(self.weights):
            self.particles = self.particles[systematic_resample(self.weights, self.rng)]
            self.weights = np.full(len(self.weights), 1.0 / len(self.weights))

    def estimate(self):
        x, y = self.weights @ self.particles[:, :2]
        yaw = np.arctan2(self.weights @ np.sin(self.particles[:, 2]), self.weights @ np.cos(self.particles[:, 2]))
        return np.array([x, y, wrap_angle(yaw)])
