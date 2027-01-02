"""The measured model with tyres that run out of grip, for friction below CARLA's default."""
import numpy as np

from ramped import RampedTwin


class SlidingTwin(RampedTwin):
    """The force of a PhysX tyre: as steep as the linear one at first, then flat at the friction."""

    def __init__(self, friction):
        super().__init__()
        self.friction = friction

    def force(self, slip):
        pull = min(self.params.grip_slope * abs(slip) / self.friction, 3.0)
        return -np.sign(slip) * self.friction * (pull - pull**2 / 3.0 + pull**3 / 27.0)
