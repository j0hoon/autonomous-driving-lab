import numpy as np
import osqp
from scipy import sparse

from adlab.lateral_model import discrete_error_model
from adlab.path import Path
from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, VehicleParams


class MPC:
    """Linear MPC condensed into a QP over the steering commands, with angle and rate limits."""

    def __init__(self, params: VehicleParams, speed: float, q_lateral=1.0, q_heading=1.0, r=1.0, horizon=30):
        self.params, self.speed, self.horizon, self.r = params, speed, horizon, r
        a, b, d = discrete_error_model(speed, params, CONTROL_DT)
        n = horizon
        powers = [np.linalg.matrix_power(a, k) for k in range(n + 1)]
        self.free = np.vstack(powers[1:])
        self.from_input, self.from_curvature = np.zeros((3 * n, n)), np.zeros((3 * n, n))
        for row in range(n):
            for col in range(row + 1):
                self.from_input[3 * row:3 * row + 3, col] = (powers[row - col] @ b)[:, 0]
                self.from_curvature[3 * row:3 * row + 3, col] = (powers[row - col] @ d)[:, 0]
        self.weighted_input = self.from_input.T * np.tile([q_lateral, q_heading, 0.0], n)

        # Predicted steering angle at the start of step k: steer_decay[k] * steer + steer_from_input[k] @ u
        self.steer_decay = a[2, 2] ** np.arange(n)
        self.steer_from_input = np.vstack([np.zeros(n), self.from_input[2:-3:3]])

        hessian = self.weighted_input @ self.from_input + r * np.eye(n)
        constraints = np.vstack([np.eye(n), np.eye(n) - self.steer_from_input])
        self.max_lead = params.max_steer_rate * params.steer_lag
        self.solver = osqp.OSQP()
        self.solver.setup(sparse.csc_matrix(np.triu(hessian)), np.zeros(n), sparse.csc_matrix(constraints),
                          *self.bounds(0.0), verbose=False, eps_abs=1e-5, eps_rel=1e-5, max_iter=20000)

    def bounds(self, steer):
        limit, decay = np.full(self.horizon, self.params.max_steer), self.steer_decay * steer
        return np.concatenate([-limit, decay - self.max_lead]), np.concatenate([limit, decay + self.max_lead])

    def __call__(self, state: State, path: Path) -> tuple[float, float]:
        s_now = path.s[path.nearest_index(state)]
        s_ahead = s_now + self.speed * CONTROL_DT * (np.arange(self.horizon) + 0.5)
        curvature = np.interp(s_ahead, path.s, path.curvature)
        x = np.array([*path.errors(state), state.steer])
        drift = self.free @ x + self.from_curvature @ curvature
        steer_ref = np.arctan(self.params.wheelbase * curvature)
        lower, upper = self.bounds(state.steer)
        self.solver.update(q=self.weighted_input @ drift - self.r * steer_ref, l=lower, u=upper)
        result = self.solver.solve()
        if result.info.status not in ("solved", "solved inaccurate"):
            raise RuntimeError(f"MPC QP failed: {result.info.status}")
        return 0.0, float(result.x[0])
