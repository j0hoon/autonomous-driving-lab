"""The speed planner of topic 03-07 with two repairs that a real car needs."""
import pathlib
import sys
from dataclasses import replace

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "03_planning" / "07_speed_planning"))

import speed_planner
from speed_planner import KNOT, YIELD, Blocked, corridor, smooth


def outward(one: Blocked):
    """The same region from the knot before its start to the knot after its end: the planner only looks at knots."""
    start, end = KNOT * np.floor(one.start / KNOT + 1e-9), KNOT * np.ceil(one.end / KNOT - 1e-9)
    move = one.speed * (one.start - start)
    return replace(one, start=start, end=end, low=one.low - move, high=one.high - move)


def search(blocked, v_start, v_wanted, v_max=18.0):
    """The search only knows speeds v_start + whole numbers, so most cars can never quite stop in it. Then we stay behind everything."""
    found = speed_planner.search(blocked, v_start, v_wanted, v_max=v_max)
    if found is not None:
        return found
    sides = (YIELD,) * len(blocked)
    smoothed = smooth(*corridor(blocked, sides), v_start, v_wanted, v_max=v_max)
    return smoothed and (smoothed[0], sides, smoothed[1])


def plan(blocked, v_start, v_wanted, **options):
    """Search for the order, then smooth. Returns (accelerations, sides, cost), or None."""
    blocked = [outward(one) for one in blocked]
    found = search(blocked, v_start, v_wanted)
    if found is None:
        return None
    smoothed = smooth(*corridor(blocked, found[1]), v_start, v_wanted, **options)
    return smoothed and (smoothed[0], found[1], smoothed[1])
