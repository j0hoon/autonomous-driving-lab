from dataclasses import dataclass

import numpy as np

from adlab.path import Path
from adlab.vehicle import State


@dataclass(frozen=True)
class PurePursuit:
    wheelbase: float
    lookahead: float

    def __call__(self, state: State, path: Path) -> tuple[float, float]:
        goal_x, goal_y = self.goal_point(state, path)
        dx, dy = goal_x - state.x, goal_y - state.y
        alpha = np.arctan2(dy, dx) - state.yaw
        curvature = 2.0 * np.sin(alpha) / np.hypot(dx, dy)
        return 0.0, float(np.arctan(self.wheelbase * curvature))

    def goal_point(self, state: State, path: Path) -> tuple[float, float]:
        nearest = path.nearest_index(state)
        distance = np.hypot(path.x[nearest:] - state.x, path.y[nearest:] - state.y)
        beyond = np.flatnonzero(distance >= self.lookahead)
        i = nearest + (beyond[0] if beyond.size else distance.size - 1)
        return path.x[i], path.y[i]
