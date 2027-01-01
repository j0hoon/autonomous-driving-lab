import numpy as np

from adlab.vehicle import wrap_angle


def motion(x, u, wheelbase, dt):
    """Exact-heading midpoint step of the bicycle model; x is (..., 3), u is (v, steer)."""
    turn = u[0] / wheelbase * np.tan(u[1]) * dt
    middle = x[..., 2] + turn / 2.0
    return np.stack([x[..., 0] + u[0] * dt * np.cos(middle), x[..., 1] + u[0] * dt * np.sin(middle),
                     x[..., 2] + turn], axis=-1)


def measure(x, landmark):
    """Range and bearing of a landmark seen from pose x."""
    dx, dy = landmark[0] - x[..., 0], landmark[1] - x[..., 1]
    return np.stack([np.hypot(dx, dy), wrap_angle(np.arctan2(dy, dx) - x[..., 2])], axis=-1)


def input_noise(x, u, wheelbase, dt, input_cov):
    """Covariance added by noisy speed and steering."""
    yaw, v, steer = x[2], *u
    B = dt * np.array([[np.cos(yaw), 0.0], [np.sin(yaw), 0.0],
                       [np.tan(steer) / wheelbase, v / wheelbase / np.cos(steer) ** 2]])
    return B @ input_cov @ B.T


def correct(x, P, innovation, S, cross):
    K = np.linalg.solve(S, cross.T).T
    P = P - K @ S @ K.T
    return x + K @ innovation, (P + P.T) / 2.0


class EKF:
    """Replaces each nonlinear function by its tangent at the current estimate."""

    def predict(self, x, P, u, wheelbase, dt, input_cov):
        middle = x[2] + u[0] / wheelbase * np.tan(u[1]) * dt / 2.0
        F = np.array([[1.0, 0.0, -u[0] * dt * np.sin(middle)], [0.0, 1.0, u[0] * dt * np.cos(middle)],
                      [0.0, 0.0, 1.0]])
        return motion(x, u, wheelbase, dt), F @ P @ F.T + input_noise(x, u, wheelbase, dt, input_cov)

    def update(self, x, P, z, landmark, R):
        dx, dy = landmark[0] - x[0], landmark[1] - x[1]
        r = np.hypot(dx, dy)
        H = np.array([[-dx / r, -dy / r, 0.0], [dy / r**2, -dx / r**2, -1.0]])
        innovation = z - measure(x, landmark)
        innovation[1] = wrap_angle(innovation[1])
        return correct(x, P, innovation, H @ P @ H.T + R, P @ H.T)


def sigma_points(x, P, kappa=0.0):
    """Points and weights that reproduce the mean and covariance of (x, P)."""
    n = len(x)
    root = np.linalg.cholesky((n + kappa) * P).T
    weights = np.full(2 * n + 1, 0.5 / (n + kappa))
    weights[0] = kappa / (n + kappa)
    return np.vstack([x, x + root, x - root]), weights


class UKF:
    """Passes sigma points through the nonlinear function and refits a Gaussian."""

    def predict(self, x, P, u, wheelbase, dt, input_cov):
        points, weights = sigma_points(x, P)
        points = motion(points, u, wheelbase, dt)
        mean = weights @ points
        spread = points - mean
        return mean, (weights * spread.T) @ spread + input_noise(x, u, wheelbase, dt, input_cov)

    def update(self, x, P, z, landmark, R):
        points, weights = sigma_points(x, P)
        readings = measure(points, landmark)
        center = measure(x, landmark)
        offsets = readings - center
        offsets[:, 1] = wrap_angle(offsets[:, 1])
        mean = weights @ offsets
        spread = offsets - mean
        innovation = z - center
        innovation[1] = wrap_angle(innovation[1])
        innovation = innovation - mean
        S = (weights * spread.T) @ spread + R
        return correct(x, P, innovation, S, (weights * (points - x).T) @ spread)
