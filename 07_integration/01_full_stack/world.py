"""The world the stack drives through: a road, a pedestrian and a car that turns in and brakes. The stack never sees this file."""
from dataclasses import dataclass, field

import numpy as np

from adlab.path import Path, s_curve
from adlab.vehicle import State

STEPS = 1200
FRONT, REAR, HALF_WIDTH, HALF_LANE = 3.6, 0.9, 0.9, 1.75  # Our car around its rear axle, and the lane.
CAR, PEDESTRIAN = (2.25, 0.9), (0.3, 0.3)  # Half length and half width around the centre.


@dataclass
class Actor:
    """Something that follows its own route with the speed profile [(time, speed), ...] once our car passes `trigger`."""
    route: Path
    profile: np.ndarray
    half_size: tuple
    trigger: float = -1.0
    started: float = field(default=np.inf, init=False)
    distance: float = field(default=0.0, init=False)

    def speed(self, t):
        return float(np.interp(t - self.started, self.profile[:, 0], self.profile[:, 1])) if t >= self.started else 0.0

    def advance(self, t, our_s, dt):
        if our_s > self.trigger and not np.isfinite(self.started):
            self.started = t
        self.distance += dt * (self.speed(t) + self.speed(t + dt)) / 2.0

    def pose(self):
        """Centre and heading."""
        r = self.route
        return tuple(float(np.interp(self.distance, r.s, v)) for v in (r.x, r.y, r.yaw))


def crossing(road, s, speed, start, side=8.0):
    """Pedestrian who walks straight across the road from the right, setting off after `start` seconds."""
    i = int(np.searchsorted(road.s, s))
    normal = np.array([-np.sin(road.yaw[i]), np.cos(road.yaw[i])])
    a, b = (np.array([road.x[i], road.y[i]]) + d * normal for d in (-side, side))
    route = Path.from_xy(np.linspace(a[0], b[0], 200), np.linspace(a[1], b[1], 200))
    return Actor(route, np.array([[0.0, 0.0], [start, 0.0], [start + 0.1, speed]]), PEDESTRIAN)


def turning_in(road, s, trigger, cruise=8.0, brake_after=9.0, brake=6.0, approach=25.0, radius=9.0):
    """Car from a side road on the right that turns into our lane, drives ahead of us, and stops hard once."""
    i = int(np.searchsorted(road.s, s))
    along = np.array([np.cos(road.yaw[i]), np.sin(road.yaw[i])])
    left = np.array([-along[1], along[0]])
    join = np.array([road.x[i], road.y[i]])
    angle = np.linspace(0.0, np.pi / 2.0, 200)
    # It arrives heading left, towards our road, and a quarter circle turns it along the lane.
    arc = join - radius * np.cos(angle[:, None]) * along + radius * (np.sin(angle[:, None]) - 1.0) * left
    lead = arc[0] - np.linspace(approach, 0.0, 300, endpoint=False)[:, None] * left
    points = np.vstack([lead, arc, np.column_stack([road.x[i + 1:], road.y[i + 1:]])])
    stop = brake_after + cruise / brake
    profile = np.array([[0.0, 6.0], [7.0, 6.0], [brake_after, cruise], [stop, 0.0], [stop + 2.0, 0.0], [stop + 7.0, cruise]])
    return Actor(Path.from_xy(points[:, 0], points[:, 1]), profile, CAR, trigger)


def busy_road(seed=0):
    """The scenario of this chapter. The seed moves the timing, so no variant can be tuned to one case."""
    rng, road = np.random.default_rng(seed), s_curve(length=300.0)
    walker = crossing(road, 60.0, rng.uniform(1.2, 1.8), rng.uniform(0.0, 3.5))
    other = turning_in(road, 135.0, rng.uniform(78.0, 90.0), rng.uniform(7.0, 9.0), rng.uniform(8.5, 11.0))
    return road, [walker, other]


def draw_noise(seed, actors):
    """Every random number of one drive, drawn in advance: equal seeds give every variant equal luck."""
    rng = np.random.default_rng(10_000 + seed)
    return {"wheel": rng.normal(size=(STEPS, 2)), "gps": rng.normal(size=(STEPS, 2)), "sight": rng.normal(size=(STEPS, max(actors, 1), 2)),
            "start": rng.normal(size=3)}


def corners(x, y, yaw, half_length, half_width):
    along, left = np.array([np.cos(yaw), np.sin(yaw)]), np.array([-np.sin(yaw), np.cos(yaw)])
    return np.array([[x, y] + a * half_length * along + b * half_width * left for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def to_box(points, x, y, yaw, half_length, half_width):
    """Distance from every point to a box, zero inside."""
    dx, dy = points[:, 0] - x, points[:, 1] - y
    along, across = np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy
    return np.hypot(np.maximum(np.abs(along) - half_length, 0.0), np.maximum(np.abs(across) - half_width, 0.0))


def clearance(car: State, actors):
    """Smallest distance between our body and any other. Zero is a crash."""
    middle = (FRONT - REAR) / 2.0
    ours = (car.x + middle * np.cos(car.yaw), car.y + middle * np.sin(car.yaw), car.yaw, (FRONT + REAR) / 2.0, HALF_WIDTH)
    gaps = [np.inf]
    for actor in actors:
        x, y, yaw = actor.pose()
        if actor.half_size == PEDESTRIAN:
            gaps.append(max(to_box(np.array([[x, y]]), *ours)[0] - PEDESTRIAN[0], 0.0))
        else:
            theirs = (x, y, yaw, *actor.half_size)
            gaps += [to_box(corners(*theirs), *ours).min(), to_box(corners(*ours), *theirs).min()]
    return float(min(gaps))
