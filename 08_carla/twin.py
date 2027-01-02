"""Small model of the CARLA car, and the closed loop shared by the model and the real thing. Needs no CARLA."""
import pathlib
import time
from dataclasses import dataclass, replace

import numpy as np

from adlab.simulation import CONTROL_DT, PHYSICS_DT, Log
from adlab.vehicle import State, VehicleParams, wrap_angle

GRAVITY = 9.81
PEDAL_MAP = pathlib.Path(__file__).parent / "00_vehicle_measurement" / "results" / "pedal_map.csv"


@dataclass(frozen=True)
class TwinParams:
    """Tesla Model 3 of CARLA 0.9.16; 00_vehicle_measurement/run.py measures every value."""

    wheelbase: float = 3.005
    rear: float = 1.69           # rear axle to centre of mass
    grip_slope: float = 14.07    # tyre stiffness per unit load [1/rad]: 20 * (1 - 1/3 + 1/27)
    inertia_ratio: float = 0.78  # k^2 / (a b)
    max_steer: float = np.deg2rad(35.0)
    max_steer_rate: float = np.deg2rad(146.0)  # away from the centre; twice as fast on the way back

    def yaw_lag(self, v):
        return self.inertia_ratio * v / (self.grip_slope * GRAVITY)

    def slip(self, curvature, v):
        """Heading error the car needs to follow a curve."""
        return curvature * v**2 / (self.grip_slope * GRAVITY)

    def as_vehicle_params(self, v):
        """What the controllers of chapter 02 should assume at speed v."""
        return VehicleParams(self.wheelbase, self.yaw_lag(v), self.max_steer, self.max_steer_rate)


class Twin:
    """Dynamic bicycle with equal grip front and rear, so the mass drops out."""

    def __init__(self, params=TwinParams()):
        self.params = params

    def start(self, y, v):
        self.x, self.y, self.yaw, self.v = 0.0, y, 0.0, v
        self.rear_vy = self.yaw_rate = self.wheel = 0.0

    def state(self) -> State:
        steer = np.arctan(self.params.wheelbase * self.yaw_rate / self.v)
        return State(self.x, self.y, float(wrap_angle(self.yaw)), self.v, float(steer))

    def wheel_angle(self):
        return self.wheel

    def tick(self, accel, steer_cmd):
        p, dt = self.params, PHYSICS_DT
        steer_cmd = np.clip(steer_cmd, -p.max_steer, p.max_steer)
        # A simplification: CARLA turns the wheels gradually within the period. It matters only for large, fast
        # steering; 01_vehicle_models/01_kinematic_bicycle/ramped.py has the version that does the same.
        change, returning = steer_cmd - self.wheel, (steer_cmd - self.wheel) * self.wheel < 0.0
        limit = p.max_steer_rate * CONTROL_DT * (2.0 if returning else 1.0)
        self.wheel += np.clip(change, -limit, limit)
        for _ in range(round(CONTROL_DT / dt)):
            front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
            rear = np.arctan(self.rear_vy / self.v)
            pull = p.grip_slope * GRAVITY / p.wheelbase
            yaw_accel = -pull / p.inertia_ratio * (front - rear)
            side = -pull * (p.rear * front + (p.wheelbase - p.rear) * rear) - self.v * self.yaw_rate
            self.rear_vy += (side - p.rear * yaw_accel) * dt
            self.yaw_rate += yaw_accel * dt
            self.v += accel * dt
            self.yaw += self.yaw_rate * dt
            self.x += (self.v * np.cos(self.yaw) - self.rear_vy * np.sin(self.yaw)) * dt
            self.y += (self.v * np.sin(self.yaw) + self.rear_vy * np.cos(self.yaw)) * dt


class Compensated:
    """A controller of chapter 02 that is told how this car corners.

    On a curve the body has to point inwards by the slip angle, so that much heading error is right and is taken away.
    The curvature comes from the path: the measured yaw rate would feed back the motion and take damping out of the loop.
    `lead` is how far ahead of the rear axle the controller looks at the car; that point stays where it really is.
    """

    def __init__(self, controller, feedforward=False, params=TwinParams(), lead=0.0):
        self.controller, self.feedforward, self.params, self.lead = controller, feedforward, params, lead

    def __call__(self, state, path):
        curvature = float(path.curvature[path.nearest_index(state)])
        yaw = state.yaw - self.params.slip(curvature, state.v)
        x = state.x + self.lead * (np.cos(state.yaw) - np.cos(yaw))
        y = state.y + self.lead * (np.sin(state.yaw) - np.sin(yaw))
        accel, steer = self.controller(replace(state, x=x, y=y, yaw=yaw), path)
        return accel, steer + (np.arctan(self.params.wheelbase * curvature) if self.feedforward else 0.0)


class PedalMap:
    """Measured acceleration over speed (rows) and pedal (columns), inverted to find the pedal."""

    def __init__(self, file=PEDAL_MAP):
        table = np.loadtxt(file, delimiter=",")
        self.pedals, self.speeds, self.accel = table[0, 1:], table[1:, 0], table[1:, 1:]

    def __call__(self, accel, v):
        row = [np.interp(v, self.speeds, column) for column in self.accel.T]
        return float(np.interp(accel, row, self.pedals))


def closed_loop(car, controller, path, y0, speed, end_margin=20.0, max_time=60.0, lost=30.0) -> Log:
    """Same loop as adlab.simulation.simulate, for anything with start, state, wheel_angle and tick."""
    car.start(y0, speed)
    rows = []
    for k in range(round(max_time / CONTROL_DT)):
        state = car.state()
        errors = path.errors(state)
        if path.s[path.nearest_index(state)] > path.s[-1] - end_margin or abs(errors[0]) > lost:
            break
        begin = time.perf_counter()
        accel, steer_cmd = controller(state, path)
        elapsed = time.perf_counter() - begin
        rows.append((k * CONTROL_DT, state.x, state.y, car.wheel_angle(), *errors, elapsed, state.yaw))
        car.tick(accel + 2.0 * (speed - state.v), steer_cmd)
    return Log(*np.array(rows).T)
