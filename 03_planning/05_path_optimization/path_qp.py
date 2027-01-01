import itertools
from dataclasses import dataclass

import numpy as np
import osqp
from scipy import sparse

from adlab.road import Road
from adlab.world import CAR_DISC_OFFSETS, CAR_DISC_RADIUS

MAX_SECOND = 0.1


@dataclass(frozen=True)
class Weights:
    offset: float = 1.0
    second: float = 200.0
    third: float = 2000.0


def difference(n, order, h):
    """Finite difference matrix of the given order with n - order rows."""
    matrix = sparse.eye(n, format="csc")
    for size in range(n, n - order, -1):
        matrix = sparse.diags([-1.0, 1.0], [0, 1], shape=(size - 1, size), format="csc") @ matrix / h
    return matrix.tocsc()


def solve(target, lower, upper, h, weights=Weights(), pin_start=True, max_second=MAX_SECOND):
    """Smooth offsets d(s) near target inside [lower, upper]. Return (d, cost), or None if infeasible."""
    n = len(target)
    second, third = difference(n, 2, h), difference(n, 3, h)
    hessian = 2.0 * h * (weights.offset * sparse.eye(n) + weights.second * second.T @ second
                         + weights.third * third.T @ third)
    gradient = -2.0 * h * weights.offset * target
    lower, upper = lower.copy(), upper.copy()
    if pin_start:
        lower[:2], upper[:2] = target[:2], target[:2]
    if np.any(lower > upper):
        return None
    # Scale the second-difference rows by h**2 so that every row has entries of order one.
    constraints = sparse.vstack([sparse.eye(n), h**2 * second], format="csc")
    limit = np.full(n - 2, h**2 * max_second)
    solver = osqp.OSQP()
    solver.setup(sparse.triu(hessian, format="csc"), gradient, constraints, np.concatenate([lower, -limit]),
                 np.concatenate([upper, limit]), verbose=False, eps_abs=1e-5, eps_rel=1e-5, max_iter=50000)
    result = solver.solve()
    if result.info.status != "solved":
        return None
    return result.x, float(result.info.obj_val + h * weights.offset * target @ target)


def corridor(road: Road, s, sides, margin=0.3):
    """Offset bounds when each obstacle is passed on the given side (+1 left, -1 right)."""
    lower, upper = np.full(len(s), -road.half_width), np.full(len(s), road.half_width)
    for (so, d, radius), side in zip(road.obstacles, sides):
        reach = radius + CAR_DISC_RADIUS + margin
        blocked = (s > so - reach - CAR_DISC_OFFSETS[-1]) & (s < so + reach)
        if side > 0:
            lower[blocked] = np.maximum(lower[blocked], d + reach)
        else:
            upper[blocked] = np.minimum(upper[blocked], d - reach)
    return lower, upper


def solve_all_sides(road: Road, s, h, weights=Weights()):
    """One QP for every left/right combination: {sides: (d, cost) or None}."""
    return {sides: solve(np.zeros(len(s)), *corridor(road, s, sides), h, weights)
            for sides in itertools.product((-1, 1), repeat=len(road.obstacles))}
