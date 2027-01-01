import numpy as np
from scipy.linalg import solve_discrete_are

from adlab.lateral_model import discrete_error_model
from adlab.path import Path
from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, VehicleParams


class LQR:
    def __init__(self, params: VehicleParams, speed: float, q_lateral=1.0, q_heading=1.0, r=1.0):
        self.wheelbase = params.wheelbase
        a, b, _ = discrete_error_model(speed, params, CONTROL_DT)
        p = solve_discrete_are(a, b, np.diag([q_lateral, q_heading, 0.0]), np.array([[r]]))
        self.gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]

    def __call__(self, state: State, path: Path) -> tuple[float, float]:
        lateral_error, heading_error = path.errors(state)
        feedforward = np.arctan(self.wheelbase * path.curvature[path.nearest_index(state)])
        x = np.array([lateral_error, heading_error, state.steer - feedforward])
        return 0.0, float(feedforward - self.gain @ x)
