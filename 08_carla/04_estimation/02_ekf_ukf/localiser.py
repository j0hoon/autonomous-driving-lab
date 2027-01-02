"""EKF of topic 04-02 on [x, y, yaw], fed by wheel speed and either the steering angle or a gyro."""
import pathlib
import sys
from dataclasses import dataclass

import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "04_estimation" / "02_ekf_ukf")]

from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, wrap_angle
from filters import correct
from twin import GRAVITY, TwinParams

CAR = TwinParams()
GPS_EVERY = 4  # Control steps of 0.05 s between fixes.
GPS_STD, SPEED_STD, WHEEL_STD, GYRO_STD = 0.5, 0.2, np.deg2rad(0.5), 0.01
START_STD = np.array([0.3, 0.3, np.deg2rad(1.0)])


@dataclass
class Localiser:
    turn: str = "gyro"  # Where the yaw rate comes from: "gyro", or "wheel" for speed and steering angle.
    slip: bool = False  # True: the rear axle moves beside the heading by v r / (c g), equation (1), and the body lags behind the wheel.
    gps_std: float = GPS_STD
    gyro_std: float = GYRO_STD

    def start(self, pose):
        self.x, self.P, self.rate = np.array(pose, dtype=float), np.diag(START_STD**2), None
        self.nis = np.nan

    def step(self, speed, wheel, gyro, fix=None):
        """Move with the motion since the last step, then correct with a GPS position if there is one."""
        before = self.rate
        if self.turn == "gyro":
            self.rate, rate_std = gyro, self.gyro_std
        else:
            self.rate, rate_std = speed * np.tan(wheel) / CAR.wheelbase, speed * WHEEL_STD / CAR.wheelbase
            if self.slip and before is not None:
                self.rate = before + (1.0 - np.exp(-CONTROL_DT / CAR.yaw_lag(speed))) * (self.rate - before)
        mean = self.rate if before is None else (before + self.rate) / 2.0  # The step lies between two readings.
        dt, slip_gain = CONTROL_DT, speed / (CAR.grip_slope * GRAVITY) if self.slip else 0.0
        direction = self.x[2] + mean * dt / 2.0 - slip_gain * mean
        c, s = np.cos(direction), np.sin(direction)
        self.x = self.x + np.array([speed * dt * c, speed * dt * s, mean * dt])
        F = np.array([[1.0, 0.0, -speed * dt * s], [0.0, 1.0, speed * dt * c], [0.0, 0.0, 1.0]])
        B = dt * np.array([[c, 0.0], [s, 0.0], [0.0, 1.0]])
        self.P = F @ self.P @ F.T + B @ np.diag([SPEED_STD**2, rate_std**2]) @ B.T
        if fix is not None:
            S = self.P[:2, :2] + self.gps_std**2 * np.eye(2)
            surprise = fix - self.x[:2]
            self.nis = surprise @ np.linalg.solve(S, surprise)
            self.x, self.P = correct(self.x, self.P, surprise, S, self.P[:, :2])


class Localised:
    """A car that only tells its controller what the localiser believes. `truth` keeps the real state of every step."""

    def __init__(self, car, localiser, sense, rng):
        self.car, self.localiser, self.sense, self.rng = car, localiser, sense, rng
        self.wheel_angle = car.wheel_angle

    def start(self, y, v):
        self.car.start(y, v)
        s = self.car.state()
        self.localiser.start(np.array([s.x, s.y, s.yaw]) + START_STD * self.rng.normal(size=3))
        self.truth, self.estimates, self.count = [], [], 0

    def state(self):
        real = self.car.state()
        speed = real.v + SPEED_STD * self.rng.normal()
        wheel = self.car.wheel_angle() + WHEEL_STD * self.rng.normal()
        fix, gyro = self.sense(self.count)
        if self.count:
            self.localiser.step(speed, wheel, gyro, fix)
        x, y, yaw = self.localiser.x
        self.truth.append(real)
        self.estimates.append((x, y, yaw))
        turning = wheel if self.localiser.turn == "wheel" else np.arctan(CAR.wheelbase * gyro / speed)
        return State(float(x), float(y), float(wrap_angle(yaw)), float(speed), float(turning))

    def tick(self, accel, steer):
        self.count += 1
        self.car.tick(accel, steer)
