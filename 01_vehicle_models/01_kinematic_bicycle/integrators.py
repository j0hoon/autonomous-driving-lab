import numpy as np


def derivative(pose, v, steer, wheelbase):
    _, _, yaw = pose
    return np.array([v * np.cos(yaw), v * np.sin(yaw), v / wheelbase * np.tan(steer)])


def euler(pose, v, steer, wheelbase, dt):
    return pose + dt * derivative(pose, v, steer, wheelbase)


def midpoint(pose, v, steer, wheelbase, dt):
    half = pose + 0.5 * dt * derivative(pose, v, steer, wheelbase)
    return pose + dt * derivative(half, v, steer, wheelbase)


def rk4(pose, v, steer, wheelbase, dt):
    k1 = derivative(pose, v, steer, wheelbase)
    k2 = derivative(pose + 0.5 * dt * k1, v, steer, wheelbase)
    k3 = derivative(pose + 0.5 * dt * k2, v, steer, wheelbase)
    k4 = derivative(pose + dt * k3, v, steer, wheelbase)
    return pose + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
