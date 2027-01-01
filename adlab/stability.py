import numpy as np

from adlab.lateral_model import discrete_error_model
from adlab.path import straight
from adlab.simulation import CONTROL_DT, Controller, simulate
from adlab.vehicle import State, VehicleParams


def spectral_radius(gain, v: float, params: VehicleParams) -> float:
    """Largest closed-loop eigenvalue magnitude for steer_cmd = -gain @ [e, heading_error, steer]."""
    a, b, _ = discrete_error_model(v, params, CONTROL_DT)
    return float(np.max(np.abs(np.linalg.eigvals(a - b @ np.atleast_2d(gain)))))


def decays(controller: Controller, v: float, params: VehicleParams, y0=0.05) -> bool:
    """Simulate a small initial offset on a straight road and check that it shrinks."""
    log = simulate(controller, straight(40.0 + 15.0 * v), State(y=y0, v=v), params)
    n = len(log.t) // 4
    return bool(np.max(np.abs(log.lateral_error[-n:])) < 0.5 * np.max(np.abs(log.lateral_error[:n])))


def boundary(holds, good: float, bad: float, tolerance: float) -> float:
    """Bisect between a value where holds() is true and one where it is false."""
    while abs(bad - good) > tolerance:
        mid = (good + bad) / 2.0
        good, bad = (mid, bad) if holds(mid) else (good, mid)
    return (good + bad) / 2.0
