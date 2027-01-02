"""Speed along a straight road: the CARLA car and a small model of it, used the same way."""
import numpy as np

from adlab.simulation import CONTROL_DT
from twin import PedalMap

DELAY = 0.12  # Seconds by which the acceleration trails the request; 05_speed_planning/run.py measures it.
FRONT, REAR, HALF_WIDTH = 3.811, 0.981, 0.95  # Bumpers from the rear axle, and half the body width.


class ModelCar:
    """The request is cut to what the brakes can do at this speed, and reached with a first-order lag."""

    def __init__(self, delay=DELAY):
        self.pedals, self.keep = PedalMap(), np.exp(-CONTROL_DT / delay)
        self.delay = delay

    def start(self, v):
        self.s, self.v, self.accel = 0.0, v, 0.0

    def tick(self, ask):
        row = [np.interp(self.v, self.pedals.speeds, column) for column in self.pedals.accel.T]
        gap = self.accel - np.clip(ask, row[0], row[-1])
        mean = (self.accel - gap) + gap * self.delay / CONTROL_DT * (1.0 - self.keep)
        self.accel += gap * (self.keep - 1.0)
        v = max(self.v + mean * CONTROL_DT, 0.0)
        self.s, self.v = self.s + (self.v + v) / 2.0 * CONTROL_DT, v


class RealCar:
    """A bridge Vehicle on a straight line. s counts from where start() hands over."""

    def __init__(self, car):
        self.car = car

    def start(self, v):
        """Reach v and hold it until the speed is steady."""
        self.car.start(0.0, v)
        for _ in range(20):
            self.car.tick(2.0 * (v - self.car.state().v), 0.0)
        self.zero = self.car.state().x
        self.read()

    def read(self):
        state = self.car.state()
        self.s, self.v = state.x - self.zero, max(state.v, 0.0)

    def request(self, ask):
        """Set the pedals, steering back to the centre line, without moving the world on."""
        state = self.car.state()
        if state.v < 0.1 and ask <= 0.0:
            self.car.command(-1.0, 0.0)
        else:
            self.car.ask(ask, np.clip(-0.02 * state.y - 0.3 * state.yaw, -0.05, 0.05))

    def tick(self, ask):
        self.request(ask)
        self.car.advance()
        self.read()
