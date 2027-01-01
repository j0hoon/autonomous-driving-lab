from dataclasses import dataclass

import numpy as np
from scipy.integrate import trapezoid

from adlab.road import Road

MAX_CURVATURE = np.tan(np.deg2rad(30.0)) / 2.7
MAX_LATERAL_ACCEL = 4.0
WEIGHTS = {"jerk": 0.1, "time": 0.1, "offset": 1.0, "speed": 1.0}


def quintic(start, end, duration):
    """Coefficients (constant first) matching value, velocity and acceleration at both ends."""
    p0, v0, a0 = start
    p1, v1, a1 = end
    t = duration
    h = p1 - p0 - v0 * t - 0.5 * a0 * t**2
    dv, da = (v1 - v0 - a0 * t) * t, (a1 - a0) * t**2
    zeros = np.zeros_like(h)
    return np.stack([zeros + p0, zeros + v0, zeros + 0.5 * a0, (10.0 * h - 4.0 * dv + 0.5 * da) / t**3,
                     (-15.0 * h + 7.0 * dv - da) / t**4, (6.0 * h - 3.0 * dv + 0.5 * da) / t**5])


def quartic(start, end_speed, duration):
    """Coefficients matching the start state and reaching end_speed with zero acceleration."""
    p0, v0, a0 = start
    t = duration
    dv, da = end_speed - v0 - a0 * t, -a0 * t
    zeros = np.zeros_like(dv)
    return np.stack([zeros + p0, zeros + v0, zeros + 0.5 * a0, (3.0 * dv - da) / (3.0 * t**2),
                     (-2.0 * dv + da) / (4.0 * t**3), zeros])


def evaluate(coefficients, t, order=0):
    """Derivative of the given order at times t (last axis)."""
    powers, factor = np.arange(6), np.ones(6)
    for k in range(order):
        factor = factor * (powers - k)
    return sum(factor[i] * coefficients[i][..., None] * t ** (i - order) for i in range(order, 6))


def to_cartesian(road: Road, t, s, d):
    """Position, heading, curvature and speed of trajectories sampled on uniform time grids t."""
    x, y = road.to_xy(s, d)
    dt = (t[..., 1] - t[..., 0])[..., None]
    vx, vy = (np.gradient(v, axis=-1, edge_order=2) / dt for v in (x, y))
    ax, ay = (np.gradient(v, axis=-1, edge_order=2) / dt for v in (vx, vy))
    speed = np.hypot(vx, vy)
    return x, y, np.arctan2(vy, vx), (vx * ay - vy * ax) / speed**3, speed


@dataclass(frozen=True)
class Plan:
    s: np.ndarray
    d: np.ndarray
    duration: float
    cost: float

    def state(self, t):
        t = np.array([t])
        return tuple(tuple(float(evaluate(c, t, k)[0]) for k in range(3)) for c in (self.s, self.d))


class LatticePlanner:
    def __init__(self, road, offsets, durations=(3.0, 4.0, 5.0), speeds=(7.0, 8.5, 10.0), target_speed=10.0,
                 margin=0.3):
        self.road, self.target_speed, self.margin = road, target_speed, margin
        grid = np.meshgrid(offsets, durations, speeds, indexing="ij")
        self.offset, self.duration, self.speed = (g.ravel() for g in grid)

    def candidates(self, s_state, d_state, points=41):
        t = self.duration[:, None] * np.linspace(0.0, 1.0, points)
        s = quartic(s_state, self.speed, self.duration)
        d = quintic(d_state, (self.offset, 0.0, 0.0), self.duration)
        x, y, yaw, curvature, speed = to_cartesian(self.road, t, evaluate(s, t), evaluate(d, t))
        feasible = np.abs(curvature).max(axis=1) < MAX_CURVATURE
        feasible &= np.abs(speed**2 * curvature).max(axis=1) < MAX_LATERAL_ACCEL
        feasible &= self.road.car_clearance(x, y, yaw).min(axis=1) > self.margin
        jerk = trapezoid(evaluate(s, t, 3) ** 2 + evaluate(d, t, 3) ** 2, t, axis=1)
        cost = (WEIGHTS["jerk"] * jerk + WEIGHTS["time"] * self.duration + WEIGHTS["offset"] * self.offset**2
                + WEIGHTS["speed"] * (self.speed - self.target_speed) ** 2)
        return s, d, x, y, feasible, cost

    def plan(self, s_state, d_state):
        """Cheapest feasible candidate, or None."""
        s, d, _, _, feasible, cost = self.candidates(s_state, d_state)
        if not feasible.any():
            return None
        best = int(np.argmin(np.where(feasible, cost, np.inf)))
        return Plan(s[:, best], d[:, best], self.duration[best], cost[best])


def drive(planner: LatticePlanner, distance, replan=0.2, substeps=4, keep_previous=True):
    """Follow each plan perfectly and replan every replan seconds. Return rows (t, s, d, s_jerk, d_jerk) or None."""
    s_state, d_state, rows, t, plan, age = (0.0, planner.target_speed, 0.0), (0.0, 0.0, 0.0), [], 0.0, None, 0.0
    while s_state[0] < distance:
        new = planner.plan(s_state, d_state)
        if new is not None:
            plan, age = new, 0.0
        elif not keep_previous or plan is None or age + replan > plan.duration:
            return None
        tau = age + np.arange(substeps) * replan / substeps
        rows.append(np.column_stack([t + tau - age, evaluate(plan.s, tau), evaluate(plan.d, tau),
                                     evaluate(plan.s, tau, 3), evaluate(plan.d, tau, 3)]))
        age += replan
        s_state, d_state = plan.state(age)
        t += replan
    return np.concatenate(rows)
