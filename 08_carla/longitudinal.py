"""Speed along a straight road: the CARLA car and a small model of it, used the same way."""
import numpy as np

from adlab.simulation import CONTROL_DT
from twin import PedalMap

# 03_planning/07_speed_planning/run.py measures these: the seconds by which the acceleration trails the request, and the share of it that arrives.
DELAY, DELAYS, BRAKE_SHARE, PUSH_SHARE = 0.12, ((10.0, 20.0), (0.107, 0.147)), ((10.0, 20.0), (0.985, 0.945)), 0.97
FRONT, REAR, HALF_WIDTH = 3.811, 0.981, 0.95  # Bumpers from the rear axle, and half the body width.


class ModelCar:
    """The request is cut to what the brakes can do at this speed, loses a few percent, and is reached with a first-order lag."""

    def __init__(self, lag=1.0, loss=1.0):
        """`lag` and `loss` scale the two measured faults; 0 switches them off."""
        self.pedals, self.lag, self.loss = PedalMap(), lag, loss

    def start(self, v):
        self.s, self.v, self.accel = 0.0, v, 0.0

    def tick(self, ask):
        row = [np.interp(self.v, self.pedals.speeds, column) for column in self.pedals.accel.T]
        share = np.interp(self.v, *BRAKE_SHARE) if ask < 0.0 else PUSH_SHARE
        gap = self.accel - np.clip(ask, row[0], row[-1]) * (1.0 - self.loss * (1.0 - share))
        delay = max(self.lag * np.interp(self.v, *DELAYS), 1e-6)
        keep = np.exp(-CONTROL_DT / delay)
        mean = (self.accel - gap) + gap * delay / CONTROL_DT * (1.0 - keep)
        self.accel += gap * (keep - 1.0)
        v = max(self.v + mean * CONTROL_DT, 0.0)
        self.s, self.v = self.s + (self.v + v) / 2.0 * CONTROL_DT, v


class RealCar:
    """A bridge Vehicle on a straight line. s counts from where start() hands over, at least `begin` metres along the road."""

    def __init__(self, car, begin=0.0):
        self.car, self.begin = car, begin

    def start(self, v):
        """Reach v and hold it until the speed is steady."""
        self.car.start(0.0, v)
        steps = 0
        while steps < 20 or self.car.state().x < self.begin:
            self.car.tick(2.0 * (v - self.car.state().v), self.hold())
            steps += 1
        self.zero = self.car.state().x
        self.read()

    def read(self):
        state = self.car.state()
        self.s, self.v = state.x - self.zero, max(state.v, 0.0)

    def hold(self):
        """Steering back to the middle of the lane."""
        state = self.car.state()
        return float(np.clip(-0.02 * state.y - 0.3 * state.yaw, -0.05, 0.05))

    def request(self, ask):
        """Set the pedals, steering back to the centre line, without moving the world on."""
        state = self.car.state()
        if state.v < 0.1 and ask <= 0.0:
            self.car.command(-1.0, 0.0)
        else:
            self.car.ask(ask, self.hold())

    def tick(self, ask):
        self.request(ask)
        self.car.advance()
        self.read()
