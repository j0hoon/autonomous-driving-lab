import time
from dataclasses import dataclass
from typing import Callable

import numpy as np

from adlab.path import Path
from adlab.vehicle import State, VehicleParams, step

CONTROL_DT = 0.05
PHYSICS_DT = 0.005

Controller = Callable[[State, Path], tuple[float, float]]


@dataclass(frozen=True)
class Log:
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    steer: np.ndarray
    lateral_error: np.ndarray
    heading_error: np.ndarray
    compute_time: np.ndarray
    yaw: np.ndarray


def simulate(controller: Controller, path: Path, initial: State, params: VehicleParams,
             end_margin=20.0, max_time=60.0) -> Log:
    """Run a controller until the vehicle is end_margin metres from the path end."""
    state, rows = initial, []
    for k in range(int(max_time / CONTROL_DT)):
        if path.s[path.nearest_index(state)] > path.s[-1] - end_margin:
            break
        start = time.perf_counter()
        accel, steer_cmd = controller(state, path)
        elapsed = time.perf_counter() - start
        rows.append((k * CONTROL_DT, state.x, state.y, state.steer, *path.errors(state), elapsed, state.yaw))
        for _ in range(round(CONTROL_DT / PHYSICS_DT)):
            state = step(state, accel, steer_cmd, params, PHYSICS_DT)
    return Log(*np.array(rows).T)


def metrics(log: Log) -> dict[str, float]:
    steer_rate = np.diff(log.steer) / CONTROL_DT
    return {
        "lateral_rms_m": float(np.sqrt(np.mean(log.lateral_error**2))),
        "lateral_max_m": float(np.max(np.abs(log.lateral_error))),
        "heading_rms_deg": float(np.rad2deg(np.sqrt(np.mean(log.heading_error**2)))),
        "steer_rate_rms_deg_s": float(np.rad2deg(np.sqrt(np.mean(steer_rate**2)))),
        "compute_mean_ms": float(np.mean(log.compute_time) * 1e3),
    }
