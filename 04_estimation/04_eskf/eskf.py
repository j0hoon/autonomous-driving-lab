from dataclasses import dataclass

import numpy as np

GRAVITY = np.array([0.0, 0.0, -9.81])
P, V, TH, BA, BG = (slice(i, i + 3) for i in range(0, 15, 3))


@dataclass(frozen=True)
class ImuNoise:
    accel: float = 0.05
    gyro: float = np.deg2rad(0.1)
    accel_bias: float = 1e-3
    gyro_bias: float = np.deg2rad(1e-3)


def skew(w):
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def exp_so3(phi):
    angle = np.linalg.norm(phi)
    K = skew(phi)
    if angle < 1e-8:
        return np.eye(3) + K
    return np.eye(3) + np.sin(angle) / angle * K + (1.0 - np.cos(angle)) / angle**2 * K @ K


def log_so3(R):
    angle = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    vee = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return vee / 2.0 if angle < 1e-8 else angle / (2.0 * np.sin(angle)) * vee


class ESKF:
    """Nominal state on the manifold, 15-dimensional Gaussian error around it."""

    def __init__(self, p, v, R, cov, noise=ImuNoise()):
        self.p, self.v, self.R = p.copy(), v.copy(), R.copy()
        self.ba, self.bg = np.zeros(3), np.zeros(3)
        self.cov, self.noise = cov.copy(), noise

    def predict(self, accel, gyro, dt):
        a, w = accel - self.ba, gyro - self.bg
        world = self.R @ a + GRAVITY
        turn = exp_so3(w * dt)

        F = np.eye(15)
        F[P, V] = dt * np.eye(3)
        F[V, TH] = -self.R @ skew(a) * dt
        F[V, BA] = -self.R * dt
        F[TH, TH] = turn.T
        F[TH, BG] = -dt * np.eye(3)
        n = self.noise
        self.cov = F @ self.cov @ F.T + np.diag(np.repeat(
            [0.0, (n.accel * dt) ** 2, (n.gyro * dt) ** 2, n.accel_bias**2 * dt, n.gyro_bias**2 * dt], 3))

        self.p = self.p + self.v * dt + 0.5 * world * dt**2
        self.v = self.v + world * dt
        self.R = self.R @ turn

    def update_position(self, z, std):
        S = self.cov[P, P] + std**2 * np.eye(3)
        K = np.linalg.solve(S, self.cov[P, :]).T
        dx = K @ (z - self.p)
        self.cov = self.cov - K @ S @ K.T
        self.cov = (self.cov + self.cov.T) / 2.0
        self._inject(dx)

    def _inject(self, dx):
        """Move the error into the nominal state, then express the covariance around the new one."""
        self.p, self.v = self.p + dx[P], self.v + dx[V]
        self.R = self.R @ exp_so3(dx[TH])
        self.ba, self.bg = self.ba + dx[BA], self.bg + dx[BG]
        G = np.eye(15)
        G[TH, TH] = np.eye(3) - skew(dx[TH]) / 2.0
        self.cov = G @ self.cov @ G.T

    def error(self, p, v, R, ba, bg):
        return np.concatenate([p - self.p, v - self.v, log_so3(self.R.T @ R), ba - self.ba, bg - self.bg])
