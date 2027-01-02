"""The measured model with one more fact: CARLA turns the wheels during the control period, not all at once at its start."""
import numpy as np

from adlab.simulation import CONTROL_DT, PHYSICS_DT
from twin import GRAVITY, Twin


class RampTwin(Twin):
    def __init__(self, rate=1.0):
        """`rate` scales the speed of the wheels."""
        super().__init__()
        self.rate = rate

    def tick(self, accel, steer_cmd):
        p, dt = self.params, PHYSICS_DT
        steer_cmd = np.clip(steer_cmd, -p.max_steer, p.max_steer)
        pull = p.grip_slope * GRAVITY / p.wheelbase
        for _ in range(round(CONTROL_DT / dt)):
            change = steer_cmd - self.wheel
            limit = self.rate * p.max_steer_rate * dt * (2.0 if change * self.wheel < 0.0 else 1.0)
            self.wheel += np.clip(change, -limit, limit)
            front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
            rear = np.arctan(self.rear_vy / self.v)
            yaw_accel = -pull / p.inertia_ratio * (front - rear)
            side = -pull * (p.rear * front + (p.wheelbase - p.rear) * rear) - self.v * self.yaw_rate
            self.rear_vy += (side - p.rear * yaw_accel) * dt
            self.yaw_rate += yaw_accel * dt
            self.v += accel * dt
            self.yaw += self.yaw_rate * dt
            self.x += (self.v * np.cos(self.yaw) - self.rear_vy * np.sin(self.yaw)) * dt
            self.y += (self.v * np.sin(self.yaw) + self.rear_vy * np.cos(self.yaw)) * dt


class LateTwin(Twin):
    """The measured model whose commands arrive one control period late."""

    def start(self, y, v):
        super().start(y, v)
        self.waiting = 0.0

    def tick(self, accel, steer_cmd):
        now, self.waiting = self.waiting, steer_cmd
        super().tick(accel, now)


class HeldStart:
    """A CARLA car that holds its lateral position while it gains speed. Without this a start drifts by up to 3 cm on the run-up."""

    def __init__(self, car):
        self.car = car
        self.state, self.wheel_angle, self.tick = car.state, car.wheel_angle, car.tick

    def start(self, y, v, run_up=35.0):
        self.car.place(-run_up, y)
        while (now := self.car.state()).x < 0.0:
            self.car.tick(2.0 * (v - now.v), float(np.clip(-0.1 * (now.y - y) - 0.6 * now.yaw, -0.05, 0.05)))
