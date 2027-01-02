"""The same experiments without CARLA: IDM of topic 06-02 on cars whose pedals trail the request, and the linear theory with that delay."""
import pathlib
import sys
from dataclasses import replace

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "06_prediction" / "02_idm_mobil")]

from adlab.simulation import CONTROL_DT
from idm import Driver, equilibrium_gap, idm, sensitivities
from longitudinal import BRAKE_SHARE, DELAYS, PUSH_SHARE

LENGTH = 4.79  # Tesla Model 3, bumper to bumper.
DT = CONTROL_DT
EVERY = 5  # Control steps between two rows that are kept.
PERIODS, SIZE = np.array([10.0, 20.0, 30.0, 45.0, 90.0]), 0.25  # The leader carries all oscillations at once [s], [m/s].
WARM, WINDOW = 90.0, 180.0  # The window holds whole numbers of every period.
ACCELS = (0.6, 1.0, 1.4, 1.8)
FOLLOWERS = 4
CRUISE_SPEEDS = np.r_[0.5:13.1:0.5]
WAVE_SPEEDS = {5.0: "city", 10.0: "city", 15.0: "highway"}
ROADS = {"city": ("Town10HD_Opt", 10.0, -68.3, False), "left": ("Town10HD_Opt", 10.0, -64.7, False),
         "highway": ("Town04_Opt", -300.0, 9.5, False), "round": ("Town03_Opt", 23.5, 0.0, True)}
DIP_CARS, DIP_SECONDS = 30, 150.0
RING_CARS, RING_SECONDS, RING_ACCELS = 12, 400.0, (0.6, 2.5)
WANTED, SLOW, LANE_CARS, LANE_SECONDS, SETTLE, WIDTH = 12.5, 7.5, 36, 200.0, 60.0, 3.5
RULES = {"none": (0.0, 3.0, False), "p0": (0.0, 3.0, True), "p02": (0.2, 3.0, True), "p1": (1.0, 3.0, True), "p0_b9": (0.0, 9.0, True)}
SEEDS = (0, 1, 2, 3)
CHANGE_TIME = 3.5


def lead_speed(t, v):
    """Speed and acceleration of a leader that oscillates with every period at once, and starts doing so gently."""
    omega = 2.0 * np.pi / PERIODS
    grow = min(t / 10.0, 1.0)
    return v + grow * SIZE * np.sin(omega * t).sum(), grow * SIZE * (omega * np.cos(omega * t)).sum()


def steady_speed(t, v):
    return v, 0.0


def dip_speed(t, v):
    drop = np.exp(-0.5 * ((t - 30.0) / 5.0) ** 2)
    return v - drop, drop * (t - 30.0) / 25.0


def gain(v, omega, p, delay=0.0, share=1.0):
    """Equation (1) of this page: how much one car amplifies an oscillation of the car ahead when its pedals trail by `delay`."""
    to_gap, to_speed, to_closing = (share * f for f in sensitivities(v, p))
    above = to_gap - 1j * omega * to_closing
    below = to_gap - omega**2 - 1j * delay * omega**3 - 1j * omega * (to_speed + to_closing)
    return np.abs(above / below)


def critical(v, omega, delay, share=1.0, p=Driver()):
    """The parameter a at which an oscillation of this frequency neither grows nor fades."""
    low, high = 0.05, 10.0
    for _ in range(50):
        middle = (low + high) / 2.0
        low, high = (low, middle) if gain(v, omega, replace(p, accel=middle), delay, share) < 1.0 else (middle, high)
    return high


def even_speed(gap, p):
    """Speed at which the equilibrium gap is `gap`."""
    low, high = 0.0, p.wanted_speed * 0.999
    for _ in range(60):
        middle = (low + high) / 2.0
        low, high = (middle, high) if equilibrium_gap(middle, p) < gap else (low, middle)
    return low


class Pedals:
    """Accelerations of many cars that trail the request."""

    def __init__(self, n, real=True):
        self.accel, self.real = np.zeros(n), real

    def __call__(self, v, ask):
        if not self.real:
            return ask
        share = np.where(ask < 0.0, np.interp(v, *BRAKE_SHARE), PUSH_SHARE)
        self.accel += (share * ask - self.accel) * (1.0 - np.exp(-CONTROL_DT / np.interp(v, *DELAYS)))
        self.accel = np.where((v <= 0.0) & (self.accel < 0.0), 0.0, self.accel)
        return self.accel


def follow(lead_speed, cars, p, real=True):
    """Speeds of a line of cars behind a leader with the given speed history, leader first."""
    v, gap, pedals, out = np.full(cars, lead_speed[0]), np.full(cars, equilibrium_gap(lead_speed[0], p)), Pedals(cars, real), []
    for now, after in zip(lead_speed[:-1], lead_speed[1:]):
        ahead = np.r_[now, v[:-1]]
        new = np.maximum(v + pedals(v, idm(v, gap, ahead, p)) * CONTROL_DT, 0.0)
        gap = gap + (ahead + np.r_[after, new[:-1]] - v - new) / 2.0 * CONTROL_DT
        v = new
        out.append(np.r_[after, v])
    return np.array(out)


def ring(cars, length, seconds, p, nudge=1.0, real=True, missing=((0.0,), (0.0,))):
    """Places and speeds of cars on a closed road; car i follows car i - 1. One car starts `nudge` metres too far ahead.

    `missing` is a table of speeds and of the acceleration that the pedal map loses there.
    """
    v = np.full(cars, even_speed(length / cars - LENGTH, p))
    s, pedals, out = -np.arange(cars) * length / cars, Pedals(cars, real), []
    s[0] += nudge
    for _ in range(round(seconds / CONTROL_DT)):
        gap = (np.roll(s, 1) - s) % length - LENGTH
        new = np.maximum(v + pedals(v, idm(v, np.maximum(gap, 0.1), np.roll(v, 1), p) - np.interp(v, *missing)) * CONTROL_DT, 0.0)
        s, v = s + (v + new) / 2.0 * CONTROL_DT, new
        out.append((s.copy(), v.copy()))
    return tuple(np.array(x) for x in zip(*out))
