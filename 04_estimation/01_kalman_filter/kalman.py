import numpy as np


def predict(x, P, F, Q):
    return F @ x, F @ P @ F.T + Q


def update(x, P, z, H, R):
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T
    residual = np.eye(len(P)) - K @ H
    return x + K @ (z - H @ x), residual @ P @ residual.T + K @ R @ K.T


def constant_velocity(dt, accel_std):
    """Transition and process noise when acceleration is random but constant within a step."""
    F = np.array([[1.0, dt], [0.0, 1.0]])
    G = np.array([[dt**2 / 2.0], [dt]])
    return F, accel_std**2 * G @ G.T


def steady_gain(dt, accel_std, position_std):
    """Closed-form steady-state gain of the constant-velocity filter."""
    index = accel_std * dt**2 / position_std
    root = (4.0 + index - np.sqrt(8.0 * index + index**2)) / 4.0
    alpha = 1.0 - root**2
    beta = 2.0 * (2.0 - alpha) - 4.0 * np.sqrt(1.0 - alpha)
    return np.array([alpha, beta / dt])


def expected_error(F, H, K, Q_true, R_true, iterations=5000):
    """Steady-state covariance of the real error when gain K runs on a system with other noise."""
    residual = np.eye(len(F)) - K @ H
    P = np.eye(len(F))
    for _ in range(iterations):
        P = residual @ (F @ P @ F.T + Q_true) @ residual.T + K @ R_true @ K.T
    return P
