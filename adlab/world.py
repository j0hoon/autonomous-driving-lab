from dataclasses import dataclass

import numpy as np

CAR_DISC_OFFSETS = np.array([0.0, 1.35, 2.7])
CAR_DISC_RADIUS = 1.3


@dataclass(frozen=True)
class World:
    """Rectangular area with axis-aligned boxes, both given as (xmin, ymin, xmax, ymax)."""
    bounds: np.ndarray
    boxes: np.ndarray

    def inflated(self, margin: float) -> "World":
        grow = margin * np.array([-1.0, -1.0, 1.0, 1.0])
        return World(self.bounds - grow, self.boxes + grow)

    def is_free(self, x, y):
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        xmin, ymin, xmax, ymax = self.bounds
        inside = (x >= xmin) & (x <= xmax) & (y >= ymin) & (y <= ymax)
        for bx0, by0, bx1, by1 in self.boxes:
            inside &= ~((x > bx0) & (x < bx1) & (y > by0) & (y < by1))
        return inside

    def segments_free(self, start, ends):
        """Check straight segments from one start point to many end points against every box."""
        start, ends = np.asarray(start, dtype=float), np.atleast_2d(np.asarray(ends, dtype=float))
        delta = ends - start
        delta = np.where(np.abs(delta) < 1e-12, 1e-12, delta)
        # Shrink the boxes slightly so that a segment sliding along a box edge counts as free.
        low = (self.boxes[None, :, :2] + 1e-9 - start) / delta[:, None, :]
        high = (self.boxes[None, :, 2:] - 1e-9 - start) / delta[:, None, :]
        enter = np.minimum(low, high).max(axis=2)
        leave = np.maximum(low, high).min(axis=2)
        hit = (np.maximum(enter, 0.0) < np.minimum(leave, 1.0)).any(axis=1)
        return ~hit

    def distance(self, x, y):
        """Distance to the nearest box or outer boundary."""
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        xmin, ymin, xmax, ymax = self.bounds
        nearest = np.minimum.reduce([x - xmin, xmax - x, y - ymin, ymax - y])
        for bx0, by0, bx1, by1 in self.boxes:
            dx, dy = np.maximum(bx0 - x, x - bx1), np.maximum(by0 - y, y - by1)
            outside = np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0))
            nearest = np.minimum(nearest, outside + np.minimum(np.maximum(dx, dy), 0.0))
        return nearest

    def car_clearance(self, x, y, yaw):
        """Distance from the car, covered by three discs, to the nearest obstacle."""
        x, y, yaw = (np.asarray(v, dtype=float)[..., None] for v in (x, y, yaw))
        centres = x + CAR_DISC_OFFSETS * np.cos(yaw), y + CAR_DISC_OFFSETS * np.sin(yaw)
        return self.distance(*centres).min(axis=-1) - CAR_DISC_RADIUS


def two_walls() -> World:
    """Two walls that force an S-shaped route from the lower left to the upper right."""
    return World(np.array([0.0, 0.0, 60.0, 40.0]),
                 np.array([[18.0, 0.0, 20.0, 26.0], [38.0, 14.0, 40.0, 40.0]]))


TWO_WALLS_START = (5.0, 5.0, 0.0)
TWO_WALLS_GOAL = (53.0, 34.0, 0.0)


def draw_world(ax, world: World):
    from matplotlib.patches import Rectangle

    for x0, y0, x1, y1 in world.boxes:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#111827"))
    xmin, ymin, xmax, ymax = world.bounds
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), aspect="equal", xlabel="x [m]", ylabel="y [m]")
