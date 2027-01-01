from dataclasses import dataclass

import numpy as np

GRAVITY = 9.81


@dataclass(frozen=True)
class DynamicParams:
    mass: float = 1500.0
    yaw_inertia: float = 2500.0
    front: float = 1.2
    rear: float = 1.5
    front_stiffness: float = 90000.0
    rear_stiffness: float = 100000.0
    friction: float = 0.9
    shape: float = 1.3

    @property
    def wheelbase(self):
        return self.front + self.rear

    @property
    def understeer(self):
        return self.mass / self.wheelbase * (self.rear / self.front_stiffness - self.front / self.rear_stiffness)


def linear_tire(slip, stiffness, load, params):
    return -stiffness * slip


def magic_formula(slip, stiffness, load, params):
    """Simplified Pacejka curve: same slope as the linear tire at zero slip, peak at friction * load."""
    peak = params.friction * load
    return -peak * np.sin(params.shape * np.arctan(stiffness / (params.shape * peak) * slip))


def derivative(state, steer, vx, params, tire):
    """state = [lateral velocity, yaw rate] at constant longitudinal speed."""
    vy, yaw_rate = state
    front_slip = np.arctan2(vy + params.front * yaw_rate, vx) - steer
    rear_slip = np.arctan2(vy - params.rear * yaw_rate, vx)
    load = params.mass * GRAVITY / params.wheelbase
    front_force = tire(front_slip, params.front_stiffness, load * params.rear, params) * np.cos(steer)
    rear_force = tire(rear_slip, params.rear_stiffness, load * params.front, params)
    return np.array([
        (front_force + rear_force) / params.mass - vx * yaw_rate,
        (params.front * front_force - params.rear * rear_force) / params.yaw_inertia,
    ])


def simulate(steer, vx, params, tire, duration=8.0, dt=0.001):
    """Hold a constant steering angle with the midpoint method and return the state history."""
    states = [np.zeros(2)]
    for _ in range(round(duration / dt)):
        half = states[-1] + 0.5 * dt * derivative(states[-1], steer, vx, params, tire)
        states.append(states[-1] + dt * derivative(half, steer, vx, params, tire))
    return np.array(states)
