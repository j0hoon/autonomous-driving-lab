"""Shared by the three learning topics: training for a chosen car, policies as small files, and the drives that test them."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "08_carla"), str(ROOT / "08_carla" / "02_control" / "04_lqr"), str(ROOT / "02_control" / "04_lqr")]

from adlab.path import Path, straight
from adlab.simulation import CONTROL_DT, Log
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, TrackingEnv, evaluate
from adlab.vehicle import VehicleParams
from lqr import LQR
from ramp import HeldStart, RampTwin
from twin import TwinParams, closed_loop

SPEED, STEPS = 10.0, 100  # Every policy learnt at this speed; a test drive lasts 5 s like an episode.
CARS = {"old": VehicleParams(), "new": TwinParams().as_vehicle_params(SPEED)}  # The car of chapter 05 and the measured CARLA car.
CAR_NAMES = {"old": "원래 차", "new": "CARLA 차의 모델"}
STARTS = 10


def learn_with(module, car):
    """`train` of DQN and SAC always makes the car of chapter 05. Hand it another one without touching the topic's code."""
    module.TrackingEnv, module.evaluate = partial(TrackingEnv, params=car), partial(evaluate, params=car)
    return module.train


def layers(net):
    return [p.detach().numpy().astype(np.float32) for p in net.parameters()]


def forward(weights, x, activation):
    """The small networks without torch."""
    for i in range(0, len(weights), 2):
        x = x @ weights[i].T + weights[i + 1]
        if i + 2 < len(weights):
            x = activation(x)
    return x


def relu(x):
    return np.maximum(x, 0.0)


def save(file, named):
    """{name: list of arrays} as one npz."""
    np.savez_compressed(file, **{f"{name}/{i}": a for name, arrays in named.items() for i, a in enumerate(arrays)})


def read(file):
    with np.load(file) as data:
        out = {}
        for key in data.files:
            out.setdefault(key.rsplit("/", 1)[0], []).append(data[key])
        return out


def lqr_policy(car):
    gain = LQR(car, SPEED, Q_LATERAL, Q_HEADING, R_STEER).gain
    return lambda obs: -(obs * OBS_SCALE) @ gain / car.max_steer


def standing_place(policy):
    """Lateral error [m] at which the policy wants no steering on a straight road: where the car comes to rest beside the centre line."""
    low, high = -1.0, 1.0
    for _ in range(40):
        middle = (low + high) / 2.0
        low, high = (middle, high) if policy(np.array([[middle, 0.0, 0.0]]) / OBS_SCALE)[0] > 0.0 else (low, middle)
    return middle


def centred(policy):
    """The same policy, moved sideways so that it rests on the centre line."""
    shift = np.array([[standing_place(policy), 0.0, 0.0]]) / OBS_SCALE
    return lambda obs: policy(obs + shift)


class Driver:
    """A policy of the straight road as a controller. `help` adds from outside what a bend needs: its steering angle and slip angle."""

    def __init__(self, policy, help=False):
        self.policy, self.help, self.params, self.commands = policy, help, TwinParams(), []

    def __call__(self, state, path):
        lateral, heading = path.errors(state)
        curvature = float(path.curvature[path.nearest_index(state)]) if self.help else 0.0
        needed = np.arctan(self.params.wheelbase * curvature)
        x = np.array([[lateral, heading - self.params.slip(curvature, state.v), state.steer - needed]])
        command = needed + float(np.clip(self.policy(x / OBS_SCALE)[0], -1.0, 1.0)) * self.params.max_steer
        self.commands.append(command)
        return 0.0, command


def starts(spread=1.0, count=STARTS):
    """Lateral offset [m] and a steering push [rad] that turns the car before the policy takes over."""
    offsets, pushes = np.random.default_rng(7).uniform(-1.0, 1.0, (count, 2)).T
    return list(zip(1.5 * spread * offsets, np.deg2rad(2.0) * spread * pushes))


def straight_drive(car, policy, start):
    """Five seconds from a start that is the same for every policy. Returns rows of e, heading error, steer, command."""
    offset, push = start
    car.start(offset, SPEED)
    for k in range(12):
        state = car.state()
        car.tick(2.0 * (SPEED - state.v), push if k < 10 else 0.0)
    driver, path, rows = Driver(policy), straight(120.0), []
    for _ in range(STEPS):
        state = car.state()
        accel, command = driver(state, path)
        rows.append((*path.errors(state), state.steer, command))
        car.tick(accel + 2.0 * (SPEED - state.v), command)
    return np.array(rows)


def cost(rows):
    """Cost of chapter 05 along one drive."""
    e, heading, _, command = np.asarray(rows).T
    return float(np.sum(Q_LATERAL * e**2 + Q_HEADING * heading**2 + R_STEER * command**2))


def road_drive(car, policy, path, help):
    """Rows of time, e, command and wheel angle along a road."""
    driver = Driver(policy, help)
    log = closed_loop(car, driver, path, 0.0, SPEED, lost=3.0)
    return np.array([log.t, log.lateral_error, driver.commands[:len(log.t)], log.steer])


def finished(rows, path):
    """Whether a road drive came to the end of the road."""
    return rows[0, -1] * SPEED > path.s[-1] - 30.0 and np.abs(rows[1]).max() < 1.75


def road_rms(rows):
    return 100.0 * float(np.sqrt(np.mean(rows[1] ** 2)))


def steer_rate(command):
    """RMS change of the steering command [deg/s]."""
    return float(np.rad2deg(np.sqrt(np.mean((np.diff(command) / CONTROL_DT) ** 2))))


def shorten(path, length):
    n = int(np.searchsorted(path.s, length))
    return Path(*(getattr(path, f)[:n] for f in ("x", "y", "yaw", "curvature", "s")))


LENGTH = 225.0  # Of the town roads: enough for the first long bend.


def drive_all(car, place, path, jobs):
    """{name: (policy, starts)} on the straight; on a road every policy drives with and without help instead."""
    arrays = {}
    for name, (policy, begin) in jobs.items():
        if place == "STRAIGHT":
            arrays[name] = np.array([straight_drive(car, policy, s) for s in begin])
        else:
            for help in (False, True):
                arrays[f"{name}/{'help' if help else 'bare'}"] = road_drive(car, policy, path, help)
    return arrays


def measure(port, file, place, jobs):
    """Drive the jobs in CARLA and keep everything, with the road, in one file."""
    import town
    from bridge import Vehicle
    with town.town_world(port, getattr(town, place).town) as world:
        frame, path = town.lane(world, getattr(town, place))
        path = shorten(path, LENGTH)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            arrays = drive_all(HeldStart(car), place, path, jobs)
        finally:
            car.actor.destroy()
    arrays["path"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
    np.savez_compressed(file, **{k: a.astype(np.float32) for k, a in arrays.items()})


def load(file):
    """Path and drives of one part."""
    with np.load(file) as data:
        arrays = {k: data[k].astype(float) for k in data.files}
    return Path(*arrays.pop("path")), arrays


def model_drives(job):
    """The same drives on the model of the CARLA car whose wheels turn during the control period."""
    results, name = job
    sys.path.insert(0, str(results.parent))
    import run
    return drive_all(RampTwin(), run.PARTS[name][0], load(results / f"{name}.npz")[0], run.PARTS[name][1])


def main(results, parts, report):
    """Command line shared by the three topics. `parts` is {name: (place, jobs)}; `report` gets the CARLA and the model drives."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", nargs="+", choices=list(parts), help="drive only these parts and do not draw")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    if not args.replot:
        for name in args.part or parts:
            measure(args.port, results / f"{name}.npz", *parts[name])
    if not args.part:
        with ProcessPoolExecutor(5) as pool:
            model = dict(zip(parts, pool.map(model_drives, [(results, name) for name in parts])))
        loaded = {name: load(results / f"{name}.npz") for name in parts}
        report({name: path for name, (path, _) in loaded.items()}, {name: drives for name, (_, drives) in loaded.items()}, model)


def spread_of(values, digits=1):
    values = np.asarray(values, dtype=float)
    return f"{values.mean():.{digits}f} ± {values.std(ddof=1):.{digits}f}"
