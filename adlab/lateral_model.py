import numpy as np
from scipy.linalg import expm

from adlab.vehicle import VehicleParams


def discrete_error_model(v: float, params: VehicleParams, dt: float):
    """Discretise x = [e, heading_error, steer] with inputs steer_cmd and path curvature."""
    a = np.array([
        [0.0, v, 0.0],
        [0.0, 0.0, v / params.wheelbase],
        [0.0, 0.0, -1.0 / params.steer_lag],
    ])
    b = np.array([[0.0, 0.0], [0.0, -v], [1.0 / params.steer_lag, 0.0]])
    block = np.zeros((5, 5))
    block[:3, :3], block[:3, 3:] = a, b
    discrete = expm(block * dt)
    return discrete[:3, :3], discrete[:3, 3:4], discrete[:3, 4:5]
