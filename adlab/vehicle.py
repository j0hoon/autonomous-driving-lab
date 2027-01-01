from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class VehicleParams:
    wheelbase: float = 2.7
    steer_lag: float = 0.2
    max_steer: float = np.deg2rad(35.0)
    max_steer_rate: float = np.deg2rad(60.0)


@dataclass(frozen=True)
class State:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    steer: float = 0.0


def wrap_angle(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def step(state: State, accel: float, steer_cmd: float, params: VehicleParams, dt: float) -> State:
    """Advance the kinematic bicycle model, with first-order steering lag, by dt."""
    steer_cmd = np.clip(steer_cmd, -params.max_steer, params.max_steer)
    steer_rate = np.clip(
        (steer_cmd - state.steer) / params.steer_lag, -params.max_steer_rate, params.max_steer_rate
    )
    steer = state.steer + steer_rate * dt
    v = state.v + accel * dt
    mean_steer, mean_v = (state.steer + steer) / 2.0, (state.v + v) / 2.0
    yaw = state.yaw + mean_v / params.wheelbase * np.tan(mean_steer) * dt
    mean_yaw = (state.yaw + yaw) / 2.0
    return State(
        x=state.x + mean_v * np.cos(mean_yaw) * dt,
        y=state.y + mean_v * np.sin(mean_yaw) * dt,
        yaw=wrap_angle(yaw),
        v=v,
        steer=steer,
    )
