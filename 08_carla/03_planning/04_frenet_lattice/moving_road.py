"""The lattice planner of topic 03-04 among CARLA's cars: several discs per car, and cars that move."""
import pathlib
import sys
from dataclasses import dataclass, field

import numpy as np

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "01_astar"), str(ROOT / "03_planning" / "04_frenet_lattice")]

from adlab.road import Road
from lattice import LatticePlanner
from lot import DISC_OFFSETS, DISC_RADIUS


@dataclass(frozen=True)
class Other:
    """A CARLA car whose middle is at s + speed * t on the road and d beside its reference line."""
    model: str
    s: float
    d: float
    speed: float = 0.0
    half: tuple = (2.5, 1.1)  # Half its length and width; the measurement replaces them.

    def discs(self):
        """Three discs (s, d, radius, speed) that cover the car."""
        piece = self.half[0] / 3.0
        return [(self.s + k * 2.0 * piece, self.d, float(np.hypot(piece, self.half[1])), self.speed) for k in (-1, 0, 1)]


@dataclass(frozen=True)
class MovingRoad(Road):
    """Road whose obstacles have a fourth column, their speed. `clock` tells at which times car_clearance is asked."""
    clock: dict = field(default_factory=dict)

    def car_clearance(self, x, y, yaw):
        return self.clearance_at(x, y, yaw, self.clock["now"] + self.clock["ahead"])

    def clearance_at(self, x, y, yaw, t):
        x, y, yaw, t = (np.asarray(v, dtype=float)[..., None, None] for v in (x, y, yaw, t))
        s, d, radius, speed = self.obstacles.T
        ox, oy = self.to_xy(s + speed * t, d)
        offsets = DISC_OFFSETS[:, None]
        gap = np.hypot(x + offsets * np.cos(yaw) - ox, y + offsets * np.sin(yaw) - oy) - radius
        return gap.min(axis=(-2, -1)) - DISC_RADIUS


class TimedPlanner(LatticePlanner):
    """The original planner, which also tells the road what time it is."""

    def __init__(self, road, offsets, replan=0.2, **options):
        super().__init__(road, offsets, **options)
        self.replan, self.calls = replan, 0
        road.clock["ahead"] = self.duration[:, None] * np.linspace(0.0, 1.0, 41)  # The grid of LatticePlanner.candidates.

    def plan(self, s_state, d_state):
        self.road.clock["now"] = self.calls * self.replan
        self.calls += 1
        return super().plan(s_state, d_state)
