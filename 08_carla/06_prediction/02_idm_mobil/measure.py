"""The drives in CARLA. Every part writes its own results/<part>.npz, so that parts can run on different servers."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))

import numpy as np

from convoy import Convoy, loop
from model import (ACCELS, CHANGE_TIME, CRUISE_SPEEDS, DIP_CARS, DIP_SECONDS, DT, EVERY, FOLLOWERS, LANE_CARS, LANE_SECONDS, LENGTH, RING_ACCELS, RING_CARS,
                   RING_SECONDS, ROADS, RULES, SEEDS, SLOW, WANTED, WARM, WAVE_SPEEDS, WIDTH, WINDOW, Driver, dip_speed, equilibrium_gap, even_speed, idm,
                   lead_speed, steady_speed)
import mobil
from mobil import Changing, RingRoad
from town import town_world

mobil.CAR_LENGTH = LENGTH
def platoons(port, v, accels, followers, seconds, history):
    """Lines of cars behind leaders with the same speed history. Speeds as [time, line, car], leader first."""
    town, x, y, left = ROADS[WAVE_SPEEDS[v]]
    driver, n = Driver(), followers + 1
    space = equilibrium_gap(v, driver) + LENGTH
    with town_world(port, town) as world:
        lane = loop(world, x, y, left)
        places = np.concatenate([-k * lane.length / len(accels) - space * np.arange(n) for k in range(len(accels))])
        convoy = Convoy(world, lane, places, climb=town.startswith("Town04"))
        a = np.repeat(accels, n)
        leaders, first = np.maximum(np.arange(len(a)) - 1, 0), np.arange(len(a)) % n == 0
        speeds, gaps = [], []
        try:
            convoy.run_up(places, v)
            for k in range(round(seconds / DT)):
                wish, push = history(k * DT, v)
                gap = convoy.gaps(leaders, LENGTH)
                each = idm(convoy.v, np.maximum(gap, 0.1), convoy.v[leaders], Driver(accel=a))
                convoy.go(np.where(first, push + 2.0 * (wish - convoy.v), each))
                speeds.append(convoy.v)
                gaps.append(gap)
        finally:
            convoy.close()
    return np.array(speeds).reshape(-1, len(accels), n)


def cruise(port):
    """What must be asked of the pedal map to hold a speed, and what arrives when 0.3 m/s^2 more or less is asked for."""
    town, x, y, left = ROADS["city"]
    rows = []
    with town_world(port, town) as world:
        convoy = Convoy(world, loop(world, x, y, left), [-60.0], trim=None)
        try:
            for v in CRUISE_SPEEDS:
                total, asked = 0.0, []
                for k in range(200):
                    total += 0.05 * (v - convoy.v[0])
                    asked.append(0.7 * total + 1.5 * (v - convoy.v[0]))
                    convoy.go([asked[-1]])
                hold, got = np.mean(asked[-20:]), []
                for more in (0.3, -0.3):
                    speeds = []
                    for _ in range(30):
                        convoy.go([hold + more])
                        speeds.append(convoy.v[0])
                    got.append((speeds[-1] - speeds[9]) / 1.0)
                    for _ in range(60):
                        convoy.go([hold + 1.5 * (v - convoy.v[0])])
                rows.append((v, hold, *got))
        finally:
            convoy.close()
    return {"rows": np.array(rows)}


def waves(port, v, history=lead_speed):
    return {"v": platoons(port, v, ACCELS, FOLLOWERS, WARM + WINDOW, history)}


def dip(port, history=dip_speed):
    return {"v": platoons(port, 10.0, (0.6,), DIP_CARS, DIP_SECONDS, history)[:, 0]}


def ring(port, accel, seconds=RING_SECONDS, watch=None, **options):
    """Cars that fill the roundabout; the first starts 1 m too far ahead."""
    town, x, y, left = ROADS["round"]
    p = Driver(accel=accel)
    with town_world(port, town, rendering=watch is not None) as world:
        lane = loop(world, x, y, left)
        places = -np.arange(RING_CARS) * lane.length / RING_CARS
        convoy = Convoy(world, lane, places, lookahead=4.0, **options)
        places[0] += 1.0
        s, v, leaders = [], [], np.roll(np.arange(RING_CARS), 1)
        try:
            convoy.run_up(places, even_speed(lane.length / RING_CARS - LENGTH, p))
            camera = watch(world) if watch else None
            for k in range(round(seconds / DT)):
                convoy.go(idm(convoy.v, np.maximum(convoy.gaps(leaders, LENGTH), 0.1), convoy.v[leaders], p))
                s.append(convoy.s)
                v.append(convoy.v)
                if camera:
                    camera(k)
        finally:
            if watch and camera:
                camera(None)
            convoy.close()
    return {"s": np.array(s)[::EVERY], "v": np.array(v)[::EVERY], "length": np.array(lane.length)}


class Lanes(RingRoad):
    """Topic 06-02's two lanes with its own MOBIL decisions, but the cars are CARLA's and need time to cross over.

    With `both`, a car that is crossing counts as a car of both lanes until it has arrived; the original counts it only in the new one.
    """

    def __init__(self, convoy, lane, wanted, changing, driver, both):
        super().__init__(convoy.lane.length, convoy.s, lane, convoy.v, wanted, changing, driver)
        self.convoy, self.both = convoy, both
        self.since = np.full(len(lane), np.inf)  # Seconds since the last change began.
        self.old = self.lane.copy()

    def neighbours(self, i, lane):
        if not self.both:
            return super().neighbours(i, lane)
        there = [j for j in range(len(self.x)) if j != i and (self.lane[j] == lane or self.since[j] < CHANGE_TIME and self.old[j] == lane)]
        if not there:
            return None, None
        ahead = [(self.x[j] - self.x[i]) % self.length for j in there]
        return there[int(np.argmin(ahead))], there[int(np.argmax(ahead))]

    def step(self, decide):
        self.x, self.v = self.convoy.s.copy(), self.convoy.v.copy()
        accel = np.array([self.accel(i, self.neighbours(i, self.lane[i])[0]) for i in range(len(self.x))])
        if self.both:
            for i in np.flatnonzero(self.since < CHANGE_TIME):
                accel[i] = min(accel[i], self.accel(i, self.neighbours(i, self.old[i])[0]))
        if decide:
            for i in np.flatnonzero(self.since >= CHANGE_TIME):
                change, pushed = self.wants_to_change(i)
                if change:
                    self.old[i], self.lane[i], self.since[i] = self.lane[i], 1 - self.lane[i], 0.0
                    self.changes += 1
                    self.forced.append(-pushed)
        u = np.clip(self.since / CHANGE_TIME, 0.0, 1.0)
        u = u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
        for one, lane, old, part in zip(self.convoy.cars, self.lane, self.old, u):
            one.shift = -WIDTH * (old + (lane - old) * part)  # Lane 0 is the left one, where the loop was measured.
        self.since += DT
        self.convoy.go(accel)
        return accel


def lanes(port, rule, seed, both=True):
    town, x, y, left = ROADS["left"]
    politeness, safe, allowed = RULES[rule]
    rng = np.random.default_rng(seed)
    wanted = np.where(rng.permutation(LANE_CARS) < LANE_CARS // 4, SLOW, WANTED)
    which = np.arange(LANE_CARS) % 2
    with town_world(port, town) as world:
        lane = loop(world, x, y, left)
        places = np.arange(LANE_CARS) * lane.length / LANE_CARS
        convoy = Convoy(world, lane, places, lookahead=6.0)
        try:
            for one, side in zip(convoy.cars, which):
                one.shift = -WIDTH * side
            convoy.run_up(places, 6.0)
            road = Lanes(convoy, which, wanted, Changing(politeness, 0.2 if allowed else np.inf, safe), Driver(accel=1.5), both)
            rows = []
            for k in range(round(LANE_SECONDS / DT)):
                accel = road.step(k % EVERY == 0)
                beside = [lane.errors(one.now)[0] for one in convoy.cars]
                rows.append(np.stack([convoy.s, convoy.v, beside, accel, road.lane]))
        finally:
            convoy.close()
    return {"rows": np.array(rows), "wanted": wanted, "changes": np.array(road.changes), "forced": np.array(road.forced), "length": np.array(lane.length)}


PARTS = {"cruise": cruise, **{f"waves_{v:g}": (lambda port, v=v: waves(port, v)) for v in WAVE_SPEEDS}, "dip": dip, "dip_still": lambda port: dip(port, steady_speed),
         **{f"still_{v:g}": (lambda port, v=v: waves(port, v, steady_speed)) for v in WAVE_SPEEDS},
         "ring_map": lambda port: ring(port, 0.6, trim=None),
         **{f"ring_{a:g}": (lambda port, a=a: ring(port, a)) for a in RING_ACCELS},
         **{f"lanes_{rule}_{seed}": (lambda port, r=rule, s=seed: lanes(port, r, s)) for rule in RULES for seed in SEEDS},
         **{f"instant_p0_{seed}": (lambda port, s=seed: lanes(port, "p0", s, both=False)) for seed in SEEDS}}
