from dataclasses import dataclass, replace

import numpy as np

from adlab.path import Path
from adlab.vehicle import State


@dataclass(frozen=True)
class Stanley:
    wheelbase: float
    gain: float

    def __call__(self, state: State, path: Path) -> tuple[float, float]:
        front = replace(
            state,
            x=state.x + self.wheelbase * np.cos(state.yaw),
            y=state.y + self.wheelbase * np.sin(state.yaw),
        )
        front_error, heading_error = path.errors(front)
        return 0.0, float(-heading_error - np.arctan2(self.gain * front_error, state.v))
