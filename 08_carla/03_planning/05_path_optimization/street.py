"""A downtown street with cars parked along the kerb and roadworks in the middle, as a corridor for the QP of topic 03-05."""
import itertools
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), *(str(ROOT / topic) for topic in ("03_planning/05_path_optimization", "02_control/02_pure_pursuit"))]

from adlab.path import Path
from adlab.road import Road
from longitudinal import FRONT, HALF_WIDTH, REAR
from path_qp import corridor, solve
from pure_pursuit import PurePursuit
from twin import Compensated, TwinParams

H, SPEED, LENGTH = 0.5, 8.0, 190.0
KERB, CENTRE_LINE, SPARE = -3.75, 5.25, 1.38  # Edges of our half of the road, measured from the lane; and half a car with mirrors plus 0.3 m.
WORKS = [(44.0, 1.4), (88.0, 0.2), (132.0, 1.1)]  # Roadworks: place along the road and beside the lane.
BESIDE = -2.75  # Where the parked cars stand, in the shoulder.


def parked_cars(room):
    """Kerbside cars (place, blueprint). The second roadworks has parked cars `room` metres before and after it."""
    return [(22.0, "vehicle.mini.cooper_s_2021"), (88.0 - room - 6.5, "vehicle.nissan.patrol_2021"), (88.0 - room, "vehicle.lincoln.mkz_2020"),
            (88.0 + room, "vehicle.audi.tt"), (88.0 + room + 6.5, "vehicle.mercedes.coupe_2020"), (152.0, "vehicle.seat.leon"), (172.0, "vehicle.mini.cooper_s_2021")]


SCENES = {"wide": 20.0, "tight": 15.5, "close": 14.0}  # 14 m was added after 15.5 m had turned out too wide for the choice to flip.
SIDES = {-1: "우", 1: "좌"}


def to_road(path, x, y, yaw):
    """Place along the road, offset from it, and angle to it."""
    i = int(np.argmin(np.hypot(path.x - x, path.y - y)))
    c, s, dx, dy = np.cos(path.yaw[i]), np.sin(path.yaw[i]), x - path.x[i], y - path.y[i]
    return path.s[i] + c * dx + s * dy, -s * dx + c * dy, (yaw - path.yaw[i] + np.pi) % (2.0 * np.pi) - np.pi


def discs(box, path):
    """Three discs (s, d, radius) that cover a box (x, y, yaw, half length, half width)."""
    x, y, yaw, length, width = box
    step = 2.0 * length / 3.0
    return [(*to_road(path, x + k * step * np.cos(yaw), y + k * step * np.sin(yaw), 0.0)[:2], np.hypot(step / 2.0, width)) for k in (-1, 0, 1)]


def bounds(path, s, parked, works, sides):
    """Corridor of the original planner for the chosen sides, cut by the kerb and the yellow line. Parked cars stay on our right. Every roadworks site is a list of boxes."""
    groups = [(discs(box, path), 1) for box in parked] + [(discs(box, path), side) for site, side in zip(works, sides) for box in site]
    everything = np.array([disc for group, _ in groups for disc in group])
    lower, upper = corridor(Road(path, 100.0, everything), s, [side for group, side in groups for _ in group])
    return np.maximum(lower, KERB + SPARE), np.minimum(upper, CENTRE_LINE - SPARE)


def plans(path, parked, works, choices=None):
    """One QP for every choice of sides at the roadworks: {sides: (offsets, cost) or None}."""
    s = np.arange(0.0, LENGTH, H)
    return {sides: solve(np.zeros(len(s)), *bounds(path, s, parked, works, sides), H)
            for sides in choices or itertools.product((-1, 1), repeat=len(works))}


def as_path(path, d):
    """The planned offsets as a path with a smooth heading and curvature."""
    s = np.arange(len(d)) * H
    fine = np.arange(0.0, s[-1], 0.1)
    from scipy.interpolate import CubicSpline
    offset = CubicSpline(s, d)(fine)
    x, y, yaw = (np.interp(fine, path.s, a) for a in (path.x, path.y, path.yaw))
    return Path.from_xy(x - offset * np.sin(yaw), y + offset * np.cos(yaw))


def driver(car=TwinParams(), lookahead=5.0):
    """Pure Pursuit as tuned in 08_carla/02_control/06_comparison."""
    return Compensated(PurePursuit(car.wheelbase, lookahead))


def outline(points=12):
    """Points around our own body, seen from the rear axle."""
    along, across = np.linspace(-REAR, FRONT, points), np.linspace(-HALF_WIDTH, HALF_WIDTH, points // 2)
    return np.vstack([np.column_stack([np.r_[along, along], np.repeat([HALF_WIDTH, -HALF_WIDTH], points)]),
                      np.column_stack([np.repeat([-REAR, FRONT], points // 2), np.r_[across, across]])])


def clearance(x, y, yaw, boxes):
    """Distance from our body to the nearest box at every moment; 0 when they touch."""
    body, c, s = outline(), np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    px, py = x[:, None] + c * body[:, 0] - s * body[:, 1], y[:, None] + s * body[:, 0] + c * body[:, 1]
    nearest = np.full(len(x), np.inf)
    for bx, by, angle, length, width in boxes:
        u, v = np.cos(angle) * (px - bx) + np.sin(angle) * (py - by), -np.sin(angle) * (px - bx) + np.cos(angle) * (py - by)
        gap = np.hypot(np.maximum(np.abs(u) - length, 0.0), np.maximum(np.abs(v) - width, 0.0))
        nearest = np.minimum(nearest, gap.min(axis=1))
        corners = np.array([(a * length, b * width) for a in (-1, 1) for b in (-1, 1)])  # A corner of the box can be nearer to our side than any of our points.
        qx, qy = bx + np.cos(angle) * corners[:, 0] - np.sin(angle) * corners[:, 1], by + np.sin(angle) * corners[:, 0] + np.cos(angle) * corners[:, 1]
        u, v = c * (qx - x[:, None]) + s * (qy - y[:, None]), -s * (qx - x[:, None]) + c * (qy - y[:, None])
        outside = np.hypot(np.maximum(np.maximum(-REAR - u, u - FRONT), 0.0), np.maximum(np.abs(v) - HALF_WIDTH, 0.0))
        nearest = np.minimum(nearest, outside.min(axis=1))
    return nearest
