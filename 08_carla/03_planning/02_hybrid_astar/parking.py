"""Hybrid A* of topic 03-02 for the Model 3, with an end that may also be driven backwards."""
import pathlib
import sys
from contextlib import contextmanager
from dataclasses import replace

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "03_planning" / "02_hybrid_astar"), str(ROOT / "08_carla"), str(pathlib.Path(__file__).parents[1] / "01_astar")]

import hybrid_astar as original
from dubins import candidates, sample
from lot import HALF_WIDTH
from twin import TwinParams

PLAN_STEER = np.deg2rad(30.0)  # As in 03-02: 5 degrees stay for the controller.
RADIUS = TwinParams.wheelbase / np.tan(PLAN_STEER)
original.RADIUS = RADIUS  # The only value of the original that changes: this car is longer.
forward_shortcut, point_table = original.shortcut, original.obstacle_distance


def backward_shortcut(world, pose, goal):
    """A Dubins curve driven in reverse is one between the two poses turned by half a circle."""
    turned = [(x, y, yaw + np.pi) for x, y, yaw in (pose, goal)]
    for signs, lengths in sorted(candidates(*turned, RADIUS), key=lambda item: item[1].sum()):
        poses = sample(turned[0], signs, lengths, RADIUS) - (0.0, 0.0, np.pi)
        if world.car_clearance(*poses.T).min() > 0.0:
            return poses, lengths.sum()
    return None


def both_shortcuts(world, pose, goal):
    """Equation (2): the cheaper of both, backwards at the price the search asks for it."""
    found = [(one[1] * price, one[0]) for one, price in ((forward_shortcut(world, pose, goal), 1.0),
                                                         (backward_shortcut(world, pose, goal), original.REVERSE_COST)) if one]
    if not found:
        return None
    cost, poses = min(found, key=lambda one: one[0])
    return poses, cost


def wide_table(world, goal):
    """The distance table, but closed where half the car does not fit: the original lets a point pass wherever it has 0.5 m on both sides.

    Cells that are closed now and were open before keep the old value, because the grid is coarser than the place of the car.
    """
    table = point_table(replace(world, boxes=world.inflated(HALF_WIDTH - 0.5).boxes), goal)
    return np.where(np.isfinite(table), table, point_table(world, goal))


@contextmanager
def replaced(backwards_end, wide):
    if backwards_end:
        original.shortcut = both_shortcuts
    if wide:
        original.obstacle_distance = wide_table
    try:
        yield
    finally:
        original.shortcut, original.obstacle_distance = forward_shortcut, point_table


def plan(world, start, goal, backwards_end=False, wide=False, **options):
    with replaced(backwards_end, wide):
        return original.hybrid_astar(world, start, goal, **options)
