"""Many CARLA cars on one closed lane. Every car gets its own acceleration; nobody uses the Traffic Manager."""
import pathlib
import sys
from dataclasses import dataclass, replace

import carla
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.path import Path
from bridge import Frame, Vehicle
from pure_pursuit import PurePursuit
from twin import GRAVITY, Compensated

HERE = Frame(0.0, 0.0)  # Map coordinates, right-handed.
EXTRA = 400  # Points that repeat the start of the loop, so that a car near the end still sees road ahead.
CRUISE = pathlib.Path(__file__).parent / "results" / "cruise.npz"


@dataclass(frozen=True)
class Loop(Path):
    """A lane that ends where it starts."""
    z: np.ndarray = None

    @property
    def length(self):
        return self.s[len(self.s) - EXTRA]

    def nearest_index(self, state):
        n = len(self.s) - EXTRA
        return int(np.argmin((self.x[:n] - state.x) ** 2 + (self.y[:n] - state.y) ** 2))

    def along(self, state):
        """Distance along the loop, finer than the points."""
        i = self.nearest_index(state)
        return float(self.s[i] + np.cos(self.yaw[i]) * (state.x - self.x[i]) + np.sin(self.yaw[i]) * (state.y - self.y[i]))

    def frame_at(self, s):
        x, y, yaw, z = (float(np.interp(s % self.length, self.s, v)) for v in (self.x, self.y, self.yaw, self.z))
        return Frame(x, y, yaw, z)


def loop(world, x, y, left=False):
    """The lane through a place given in CARLA's coordinates, until it closes. At forks it goes straight on, or as far left as it can."""
    points = [world.get_map().get_waypoint(carla.Location(x, y, 0.0))]
    turn = lambda p, yaw: (p.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0
    while len(points) < 20 or points[-1].transform.location.distance(points[0].transform.location) > 0.75:
        ways, yaw = points[-1].next(0.5), points[-1].transform.rotation.yaw
        end = (lambda p: p.next_until_lane_end(0.5)[-1]) if len(ways) > 1 else (lambda p: p)
        points.append(min(ways, key=lambda p: turn(end(p), yaw) if left else abs(turn(end(p), yaw))))
        if len(points) > 10000:
            raise RuntimeError("this lane never comes back")
    xyz = np.array([(p.transform.location.x, -p.transform.location.y, p.transform.location.z) for p in points[:-1]])
    xyz = np.vstack([xyz, xyz[:1]])
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xyz[:, :2], axis=0).T))]
    curve, fine = CubicSpline(s, xyz, bc_type="periodic"), np.linspace(0.0, s[-1], round(s[-1] / 0.1), endpoint=False)
    (px, py, pz), (dx, dy, _) = curve(fine).T, curve(fine, 1).T
    yaw = np.unwrap(np.arctan2(dy, dx))
    turned = 2.0 * np.pi * np.round((yaw[-1] - yaw[0]) / (2.0 * np.pi))  # By one round.
    bend = gaussian_filter1d(np.diff(np.r_[yaw, yaw[0] + turned]) / fine[1], 10.0, mode="wrap")
    again = lambda a, more=0.0: np.r_[a, a[:EXTRA] + more]
    return Loop(again(px), again(py), again(yaw, turned), again(bend), again(fine, s[-1]), again(pz))


class Driven:
    """One car on a loop. `go` takes the acceleration a driver model wants and steers along the lane."""

    def __init__(self, world, lane, s, color, climb=False, lookahead=5.0, trim=CRUISE):
        """`trim` names the measured error of the pedal map near constant speed, or is None to use the map as it is."""
        self.car = Vehicle(world, frame=lane.frame_at(s))
        self.car.frame = HERE
        self.lane, self.climb, self.steer = lane, climb, Compensated(PurePursuit(self.car.wheelbase, lookahead))
        self.trim = np.load(trim)["rows"][:, :2].T if trim else np.zeros((2, 2))
        self.shift = 0.0  # Where the car should be beside the lane, left positive [m].

    def read(self):
        """Position of the rear axle along the loop, and speed."""
        self.now = self.car.state()
        self.s, self.v = self.lane.along(self.now), max(self.now.v, 0.0)

    def go(self, accel):
        if self.v < 0.1 and accel <= 0.0:
            return self.car.command(-1.0, 0.0)
        if self.climb:  # Gravity along the road, which the measured pedal map does not know.
            accel += GRAVITY * np.sin(np.deg2rad(self.car.actor.get_transform().rotation.pitch))
        accel += np.interp(self.v, *self.trim)
        state = self.now
        if self.shift:
            yaw = self.lane.yaw[self.lane.nearest_index(state)]
            state = replace(state, x=state.x + self.shift * np.sin(yaw), y=state.y - self.shift * np.cos(yaw))
        self.car.ask(accel, self.steer(state, self.lane)[1] if self.v > 0.5 else 0.0)


class Convoy:
    """Cars in the order in which they drive: car i follows car i - 1."""

    def __init__(self, world, lane, places, **options):
        self.world, self.lane, self.cars = world, lane, []
        try:
            for s in places:
                self.cars.append(Driven(world, lane, s, "255,255,255", **options))
        except Exception:
            self.close()
            raise
        self.read()

    def read(self):
        for one in self.cars:
            one.read()
        self.s, self.v = np.array([one.s for one in self.cars]), np.array([one.v for one in self.cars])

    def gaps(self, leaders, length):
        """Bumper to bumper, to the car with the index in `leaders`."""
        return (self.s[leaders] - self.s) % self.lane.length - length

    def go(self, accels):
        for one, accel in zip(self.cars, accels):
            one.go(float(accel))
        self.cars[0].car.advance(*(one.car for one in self.cars[1:]))
        self.read()

    def run_up(self, places, speed, seconds=25.0):
        """Bring every car to its place in a formation that moves with the given speed."""
        places, moved, v = np.asarray(places, float), 0.0, 0.0
        for k in range(round(seconds / 0.05)):
            push = min(1.5, (speed - v) / 0.05)
            v, moved = v + push * 0.05, moved + v * 0.05
            behind = (places + moved - self.s + self.lane.length / 2.0) % self.lane.length - self.lane.length / 2.0
            self.go(push + 1.0 * behind + 2.0 * (v - self.v))

    def close(self):
        for one in self.cars:
            if not one.car.actor.destroy():
                break  # The server is gone; asking again for every car would hold its port for half an hour.
