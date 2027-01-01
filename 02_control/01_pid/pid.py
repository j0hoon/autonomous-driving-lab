from dataclasses import dataclass, field

import numpy as np

from adlab.path import Path
from adlab.simulation import CONTROL_DT
from adlab.vehicle import State


@dataclass
class LateralPID:
    kp: float
    ki: float
    kd: float
    integral: float = field(default=0.0, init=False)

    def __call__(self, state: State, path: Path) -> tuple[float, float]:
        lateral_error, heading_error = path.errors(state)
        self.integral += lateral_error * CONTROL_DT
        error_rate = state.v * np.sin(heading_error)
        return 0.0, -(self.kp * lateral_error + self.ki * self.integral + self.kd * error_rate)
