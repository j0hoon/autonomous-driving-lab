"""Roads of CARLA's own towns as paths of this repository."""
from contextlib import contextmanager
from dataclasses import dataclass

import carla
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from adlab.path import Path
from bridge import Frame, stepping

STEP = 0.5  # Distance between the lane points we read from the map [m].


@dataclass(frozen=True)
class Road:
    """A place to start, in CARLA's coordinates, on a straight piece with at least 40 m behind it."""
    town: str
    x: float
    y: float
    length: float
    turn: float = 0.0  # Change of heading at the first junction [deg], left positive.


DOWNTOWN = Road("Town10HD_Opt", 22.0, -68.0, 340.0)
HIGHWAY = Road("Town04_Opt", -413.0, 6.0, 500.0)
STRAIGHT = Road("Town04_Opt", 13.0, 175.0, 380.0)  # Highway with a free lane on both sides, 3.5 m away.
SIDE_STREET = Road("Town10HD_Opt", -38.0, 16.1, 230.0, 90.0)  # Meets DOWNTOWN from the left; its lane turns left there.


def turned(way, wanted):
    """How well a way through a junction fits the wanted turn; of two equal ones the longer, which ends in the outer lane."""
    ahead = way.next_until_lane_end(STEP)
    change = (way.transform.rotation.yaw - ahead[-1].transform.rotation.yaw + 180.0) % 360.0 - 180.0
    return -round(abs(change - wanted) / 20.0), len(ahead)


@contextmanager
def town_world(port, town, rendering=False):
    client = carla.Client("127.0.0.1", port)
    client.set_timeout(90.0)
    world = client.get_world()
    if not world.get_map().name.endswith(town):
        world = client.load_world(town)
    with stepping(world, rendering):
        for light in world.get_actors().filter("traffic.traffic_light"):  # Nobody here obeys them, so they should not claim otherwise.
            light.set_state(carla.TrafficLightState.Green)
            light.freeze(True)
        yield world


def lane(world, road):
    """Frame at the start of the road and the middle of its lane as a Path in that frame. At forks the lane goes straight on, except for `road.turn`."""
    points = [world.get_map().get_waypoint(carla.Location(road.x, road.y, 0.0))]
    wanted = road.turn
    while len(points) * STEP <= road.length:
        ways = points[-1].next(STEP)
        if wanted and len(ways) > 1:
            points.append(max(ways, key=lambda p: turned(p, wanted)))
            wanted = 0.0
            points += points[-1].next_until_lane_end(STEP)
            continue
        yaw = points[-1].transform.rotation.yaw
        points.append(min(ways, key=lambda p: abs((p.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0)))
    start = points[0].transform
    frame = Frame(start.location.x, -start.location.y, -np.deg2rad(start.rotation.yaw), start.location.z)
    xy = np.array([frame.find(p.transform.location.x, p.transform.location.y) for p in points])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    curve, fine = CubicSpline(s, xy), np.arange(0.0, s[-1], 0.1)
    (x, y), (dx, dy) = curve(fine).T, curve(fine, 1).T
    yaw = np.unwrap(np.arctan2(dy, dx))
    return frame, Path(x, y, yaw, gaussian_filter1d(np.gradient(yaw, fine), 10.0), fine)  # The map jumps from straight to arc.


def in_frame(frame, own, path):
    """A path that belongs to the frame `own`, in another frame."""
    turn = own.yaw - frame.yaw
    xy = np.array([frame.find(p.x, p.y) for p in (own.place(x, y).location for x, y in zip(path.x, path.y))])
    return Path(*xy.T, path.yaw + turn, path.curvature, path.s)
