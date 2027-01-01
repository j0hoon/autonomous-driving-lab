"""Speed planning on the ST graph: search for the order of passing, then smooth inside the chosen corridor."""
import itertools
from dataclasses import dataclass

import numpy as np
import osqp
from scipy import sparse

HORIZON, KNOT, STAGE = 8.0, 0.25, 1.0  # s. One search stage holds four knots of the smooth plan.
ACCELS = np.arange(-4.0, 3.0)  # Accelerations of the search, 1 m/s^2 apart.
YIELD, PASS = -1, 1
TIMES = np.arange(0.0, HORIZON + KNOT / 2.0, KNOT)


@dataclass(frozen=True)
class Blocked:
    """Part of the ST graph our front bumper must avoid: [low, high] + speed * (t - start) for start <= t <= end."""
    start: float
    end: float
    low: float
    high: float
    speed: float = 0.0

    def bounds(self, t):
        move = self.speed * (t - self.start)
        return self.low + move, self.high + move, (t >= self.start - 1e-9) & (t <= self.end + 1e-9)


@dataclass(frozen=True)
class Weights:
    speed: float = 1.0
    accel: float = 2.0
    jerk: float = 2.0


def search(blocked, v_start, v_wanted, v_max=18.0, weights=Weights()):
    """Exact dynamic programming over (time, distance, speed). Returns (accelerations, sides, cost), or None.

    With 1 s stages and accelerations 1 m/s^2 apart, distances fall on a 0.5 m lattice that shifts by v_start every stage,
    so no state is ever rounded.
    """
    stages, per_stage = round(HORIZON / STAGE), round(STAGE / KNOT)
    first = -int(np.floor(v_start))
    speeds = v_start + np.arange(first, int(np.floor(v_max - v_start)) + 1)
    zero = -2 * first * stages  # Index of a car that kept its starting speed.
    cells = zero + 2 * (len(speeds) - 1 + first) * stages + 1
    cost = np.full((cells, len(speeds)), np.inf)
    cost[zero, -first] = 0.0
    parents = []
    offsets = KNOT * np.arange(1, per_stage + 1)
    for k in range(stages):
        following = np.full_like(cost, np.inf)
        parent = np.full(cost.shape, -1)
        s = k * STAGE * v_start + 0.5 * (np.arange(cells) - zero)
        for i, accel in enumerate(ACCELS):
            jump = int(accel)
            for j, v in enumerate(speeds):
                if not (0 <= j + jump < len(speeds)) or not np.isfinite(cost[:, j]).any():
                    continue
                path = s[:, None] + v * offsets + accel * offsets**2 / 2.0
                free = np.ones(cells, dtype=bool)
                for one in blocked:
                    low, high, active = one.bounds(k * STAGE + offsets)
                    free &= ~np.any(active & (path > low + 1e-9) & (path < high - 1e-9), axis=1)
                middle = v + accel * (offsets - KNOT / 2.0)
                step = KNOT * (weights.speed * np.sum((middle - v_wanted) ** 2) + weights.accel * per_stage * accel**2)
                shift = 2 * (j + first) + jump  # Half metres gained beyond v_start * STAGE.
                source = np.arange(max(0, -shift), min(cells, cells - shift))
                reached = np.where(free[source], cost[source, j] + step, np.inf)
                target = source + shift
                better = reached < following[target, j + jump] - 1e-9
                following[target[better], j + jump] = reached[better]
                parent[target[better], j + jump] = i
        parents.append(parent)
        cost = following
    if not np.isfinite(cost).any():
        return None
    cell, j = np.unravel_index(np.argmin(cost), cost.shape)
    best, accels = cost[cell, j], []
    for parent in reversed(parents):
        i = parent[cell, j]
        accels.append(ACCELS[i])
        j -= int(ACCELS[i])
        cell -= 2 * (j + first) + int(ACCELS[i])
    accels = np.repeat(accels[::-1], per_stage)
    s, _ = roll_out(accels, v_start)
    return accels, sides_of(s, blocked), best


def roll_out(accels, v_start):
    v = v_start + KNOT * np.r_[0.0, np.cumsum(accels)]
    return np.r_[0.0, np.cumsum(KNOT * (v[:-1] + v[1:]) / 2.0)], v


def sides_of(s, blocked):
    """Whether the plan stays behind (YIELD) or ahead (PASS) of every blocked region."""
    sides = []
    for one in blocked:
        low, high, active = one.bounds(TIMES)
        sides.append(PASS if np.any(active & (s > (low + high) / 2.0)) else YIELD)
    return tuple(sides)


def corridor(blocked, sides, s_max=1e3):
    lower, upper = np.zeros(len(TIMES)), np.full(len(TIMES), s_max)
    for one, side in zip(blocked, sides):
        low, high, active = one.bounds(TIMES)
        if side == YIELD:
            upper[active] = np.minimum(upper[active], low[active])
        else:
            lower[active] = np.maximum(lower[active], high[active])
    return lower, upper


def smooth(lower, upper, v_start, v_wanted, accel_start=0.0, v_max=18.0, weights=Weights(), eps=1e-6):
    """QP over piecewise constant accelerations. Returns (accelerations, cost), or None if the corridor cannot be followed."""
    if np.any(lower > upper):
        return None
    n = len(TIMES) - 1
    to_speed = KNOT * np.tril(np.ones((n, n)))  # Speeds at the end of every knot.
    to_middle = to_speed - KNOT / 2.0 * np.eye(n)
    to_distance = KNOT * np.tril(np.ones((n, n))) @ to_middle
    jumps = (np.eye(n) - np.eye(n, k=-1)) / KNOT
    first = np.eye(n)[0] * accel_start / KNOT
    hessian = 2.0 * KNOT * (weights.speed * to_middle.T @ to_middle + weights.accel * np.eye(n) + weights.jerk * jumps.T @ jumps)
    gradient = 2.0 * KNOT * (weights.speed * (v_start - v_wanted) * to_middle.sum(axis=0) - weights.jerk * jumps.T @ first)
    constant = KNOT * (weights.speed * n * (v_start - v_wanted) ** 2 + weights.jerk * first @ first)
    travelled = v_start * TIMES[1:]
    rows = np.vstack([to_distance, to_speed, np.eye(n)])
    low = np.r_[lower[1:] - travelled, np.full(n, -v_start), np.full(n, ACCELS[0])]
    high = np.r_[upper[1:] - travelled, np.full(n, v_max - v_start), np.full(n, ACCELS[-1])]
    solver = osqp.OSQP()
    solver.setup(sparse.csc_matrix(np.triu(hessian)), gradient, sparse.csc_matrix(rows), low, high, verbose=False,
                 eps_abs=eps, eps_rel=eps, max_iter=50000)
    result = solver.solve()
    if result.info.status != "solved":
        return None
    return result.x, float(result.info.obj_val + constant)


def plan(blocked, v_start, v_wanted, **options):
    """Search for the order, then smooth. Returns (accelerations, sides, cost), or None."""
    found = search(blocked, v_start, v_wanted)
    if found is None:
        return None
    smoothed = smooth(*corridor(blocked, found[1]), v_start, v_wanted, **options)
    return smoothed and (smoothed[0], found[1], smoothed[1])


def best_of_all(blocked, v_start, v_wanted, **options):
    """Reference answer: one QP for every combination of sides. Returns {sides: (accelerations, cost) or None}."""
    return {sides: smooth(*corridor(blocked, sides), v_start, v_wanted, **options)
            for sides in itertools.product((YIELD, PASS), repeat=len(blocked))}
