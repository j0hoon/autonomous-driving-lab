"""Interacting Multiple Model filter: one Kalman filter per way of moving, mixed by how well each explains the data."""
import numpy as np

H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])


def turning(rate, dt):
    """State [x, y, vx, vy] that turns at a constant rate; rate 0 is a straight line."""
    c, s = np.cos(rate * dt), np.sin(rate * dt)
    along, across = (dt, 0.0) if abs(rate) < 1e-9 else (s / rate, (1.0 - c) / rate)
    return np.array([[1.0, 0.0, along, -across], [0.0, 1.0, across, along], [0.0, 0.0, c, -s], [0.0, 0.0, s, c]])


def process_noise(accel_std, dt):
    G = np.vstack([dt**2 / 2.0 * np.eye(2), dt * np.eye(2)])
    return accel_std**2 * G @ G.T


class IMM:
    def __init__(self, x, P, rates, accel_std, dt, noise_std, switch):
        """switch is the probability per step of leaving the current model."""
        n = len(rates)
        self.F = np.array([turning(rate, dt) for rate in rates])
        self.Q, self.R = process_noise(accel_std, dt), noise_std**2 * np.eye(2)
        self.rates = np.array(rates)
        self.stay = np.eye(n) if n == 1 else np.full((n, n), switch / (n - 1)) + (1.0 - switch - switch / (n - 1)) * np.eye(n)
        self.x, self.P = np.tile(x, (n, 1)).astype(float), np.tile(P, (n, 1, 1)).astype(float)
        self.weights = np.full(n, 1.0 / n)

    def step(self, z):
        # Mix: every filter starts from the blend that could have led to its model, equation (2).
        expected = self.weights @ self.stay
        mixing = self.stay * self.weights[:, None] / expected
        mean = mixing.T @ self.x
        spread = self.x[:, None, :] - mean[None, :, :]
        cov = np.einsum("ij,ikl->jkl", mixing, self.P) + np.einsum("ij,ijk,ijl->jkl", mixing, spread, spread)
        # Filter: an ordinary Kalman filter per model.
        likelihood = np.zeros(len(self.weights))
        for j, F in enumerate(self.F):
            x, P = F @ mean[j], F @ cov[j] @ F.T + self.Q
            S = H @ P @ H.T + self.R
            K = np.linalg.solve(S, H @ P).T
            gap = z - H @ x
            self.x[j] = x + K @ gap
            left = np.eye(4) - K @ H
            self.P[j] = left @ P @ left.T + K @ self.R @ K.T
            likelihood[j] = -0.5 * (gap @ np.linalg.solve(S, gap) + np.log(np.linalg.det(S)))
        # Weigh: models that predicted the measurement well gain probability, equation (3).
        weights = expected * np.exp(likelihood - likelihood.max())
        self.weights = weights / weights.sum()
        return self.estimate()

    def estimate(self):
        """Mean and covariance of the mixture, equation (4)."""
        mean = self.weights @ self.x
        spread = self.x - mean
        return mean, np.einsum("i,ikl->kl", self.weights, self.P) + np.einsum("i,ij,ik->jk", self.weights, spread, spread)

    def forecast(self, seconds):
        """Expected position after the given time if every model keeps its way of moving."""
        return self.weights @ np.array([(turning(rate, seconds) @ x)[:2] for rate, x in zip(self.rates, self.x)])
