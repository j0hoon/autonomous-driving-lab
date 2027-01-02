"""The measured model with front wheels that turn gradually within a control period. 08_carla/twin.py moves them in one jump."""
import numpy as np

from adlab.simulation import CONTROL_DT, PHYSICS_DT
from twin import GRAVITY, Twin, TwinParams


class RampedTwin(Twin):
    """Same equations of motion, speeds and limits as Twin. Nothing here was fitted to a drive."""

    def __init__(self, params=TwinParams(), period=CONTROL_DT):
        super().__init__(params)
        self.period = period

    def force(self, slip):
        """Sideways force per unit load, for a tyre that never runs out of grip."""
        return -self.params.grip_slope * slip

    def tick(self, accel, steer_cmd):
        p, dt = self.params, PHYSICS_DT
        steer_cmd = np.clip(steer_cmd, -p.max_steer, p.max_steer)
        for _ in range(round(self.period / dt)):
            change = steer_cmd - self.wheel
            limit = p.max_steer_rate * dt * (2.0 if change * self.wheel < 0.0 else 1.0)
            self.wheel += np.clip(change, -limit, limit)
            front = self.force(np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel)
            rear = self.force(np.arctan(self.rear_vy / self.v))
            yaw_accel = GRAVITY / (p.wheelbase * p.inertia_ratio) * (front - rear)
            side = GRAVITY / p.wheelbase * (p.rear * front + (p.wheelbase - p.rear) * rear) - self.v * self.yaw_rate
            self.rear_vy += (side - p.rear * yaw_accel) * dt
            self.yaw_rate += yaw_accel * dt
            self.v += accel * dt
            self.yaw += self.yaw_rate * dt
            self.x += (self.v * np.cos(self.yaw) - self.rear_vy * np.sin(self.yaw)) * dt
            self.y += (self.v * np.sin(self.yaw) + self.rear_vy * np.cos(self.yaw)) * dt
