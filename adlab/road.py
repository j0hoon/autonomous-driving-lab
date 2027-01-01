from dataclasses import dataclass

import numpy as np

from adlab.path import Path, s_curve
from adlab.world import CAR_DISC_OFFSETS, CAR_DISC_RADIUS


@dataclass(frozen=True)
class Road:
    """Reference path with a drivable half width for the rear axle and disc obstacles (s, d, radius)."""
    path: Path
    half_width: float
    obstacles: np.ndarray

    def to_xy(self, s, d):
        x, y, yaw = (np.interp(s, self.path.s, v) for v in (self.path.x, self.path.y, self.path.yaw))
        return x - d * np.sin(yaw), y + d * np.cos(yaw)

    def car_clearance(self, x, y, yaw):
        """Distance from the car, covered by three discs, to the nearest obstacle."""
        x, y, yaw = (np.asarray(v, dtype=float)[..., None, None] for v in (x, y, yaw))
        offsets = CAR_DISC_OFFSETS[:, None]
        ox, oy = self.to_xy(self.obstacles[:, 0], self.obstacles[:, 1])
        gap = np.hypot(x + offsets * np.cos(yaw) - ox, y + offsets * np.sin(yaw) - oy) - self.obstacles[:, 2]
        return gap.min(axis=(-2, -1)) - CAR_DISC_RADIUS


def obstacle_road() -> Road:
    return Road(s_curve(length=200.0), 4.0, np.array([[45.0, 0.5, 0.8], [85.0, -0.8, 0.8], [125.0, 0.6, 0.8]]))


def draw_road(ax, road: Road, length=170.0):
    from matplotlib.patches import Circle

    s = np.linspace(0.0, length, 800)
    ax.plot(*road.to_xy(s, 0.0), "--", color="#6B7280", linewidth=1, label="reference")
    for side in (-1, 1):
        ax.plot(*road.to_xy(s, side * (road.half_width + 1.3)), color="#111827", linewidth=1)
    for so, d, radius in road.obstacles:
        ax.add_patch(Circle(road.to_xy(so, d), radius, color="#DC2626"))
    ax.set(xlabel="x [m]", ylabel="y [m]", aspect="equal")
