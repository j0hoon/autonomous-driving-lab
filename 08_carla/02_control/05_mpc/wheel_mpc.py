"""The MPC of topic 02-05 with the limit this car has: its wheels can only turn so far in one control period."""
import numpy as np
import osqp
from scipy import sparse

from adlab.simulation import CONTROL_DT
from mpc import MPC


class WheelMPC(MPC):
    """|u_k - u_(k-1)| <= rate * period, equation (3), in place of |u_k - steer_k| <= rate * lag. Make a new one for every drive."""

    def __init__(self, params, speed, **options):
        self.last = 0.0
        super().__init__(params, speed, **options)
        n = self.horizon
        hessian = self.weighted_input @ self.from_input + self.r * np.eye(n)
        constraints = np.vstack([np.eye(n), np.eye(n) - np.eye(n, k=-1)])
        self.solver = osqp.OSQP()
        self.solver.setup(sparse.csc_matrix(np.triu(hessian)), np.zeros(n), sparse.csc_matrix(constraints),
                          *self.bounds(0.0), verbose=False, eps_abs=1e-5, eps_rel=1e-5, max_iter=20000)

    def bounds(self, steer):
        limit, turn = np.full(self.horizon, self.params.max_steer), np.full(self.horizon, self.params.max_steer_rate * CONTROL_DT)
        before = np.zeros(self.horizon)
        before[0] = self.last
        return np.concatenate([-limit, before - turn]), np.concatenate([limit, before + turn])

    def __call__(self, state, path):
        accel, self.last = super().__call__(state, path)
        return accel, self.last
