from dataclasses import dataclass

import numpy as np

from idm import Driver, idm

CAR_LENGTH = 4.5


@dataclass(frozen=True)
class Changing:
    politeness: float = 0.2
    threshold: float = 0.2  # Gain in acceleration that makes a change worth it.
    safe_brake: float = 3.0  # Strongest braking a change may force on the new follower.


class RingRoad:
    """Two lanes that close on themselves. Every car follows IDM and changes lanes by MOBIL."""

    def __init__(self, length, x, lane, v, wanted, changing=Changing(), driver=Driver()):
        self.length, self.changing, self.driver = length, changing, driver
        self.x, self.lane, self.v = np.array(x, float), np.array(lane), np.array(v, float)
        self.wanted = np.array(wanted, float)
        self.changes, self.forced, self.resting = 0, [], np.zeros(len(self.x))

    def accel(self, i, lead):
        """IDM acceleration of car i behind car lead; i or lead may be None."""
        if i is None:
            return 0.0
        free = Driver(self.wanted[i], self.driver.headway, self.driver.accel, self.driver.brake, self.driver.min_gap)
        if lead is None or lead == i:
            return float(idm(self.v[i], 1e6, self.v[i], free))
        gap = (self.x[lead] - self.x[i]) % self.length - CAR_LENGTH
        return float(idm(self.v[i], max(gap, 0.1), self.v[lead], free))

    def neighbours(self, i, lane):
        """Nearest car ahead and behind car i in a lane, without i itself."""
        others = [j for j in range(len(self.x)) if self.lane[j] == lane and j != i]
        if not others:
            return None, None
        ahead = [(self.x[j] - self.x[i]) % self.length for j in others]
        return others[int(np.argmin(ahead))], others[int(np.argmax(ahead))]

    def wants_to_change(self, i):
        """MOBIL: is it safe, equation (5), and worth it, equation (6)? Returns (decision, braking of the new follower)."""
        rule = self.changing
        lead, follower = self.neighbours(i, self.lane[i])
        new_lead, new_follower = self.neighbours(i, 1 - self.lane[i])
        for j, ahead, behind in [(new_lead, new_lead, i), (new_follower, i, new_follower)]:
            if j is not None and (self.x[ahead] - self.x[behind]) % self.length < CAR_LENGTH + 0.5:
                return False, 0.0
        pushed = self.accel(new_follower, i)
        if pushed < -rule.safe_brake:
            return False, pushed
        gain = self.accel(i, new_lead) - self.accel(i, lead)
        others = pushed - self.accel(new_follower, new_lead) + self.accel(follower, lead) - self.accel(follower, i)
        return gain + rule.politeness * others > rule.threshold, pushed

    def step(self, dt, rest=3.0):
        """Everyone accelerates together; then cars may change lanes one by one, at most once every rest seconds."""
        accel = np.array([self.accel(i, self.neighbours(i, self.lane[i])[0]) for i in range(len(self.x))])
        v = np.maximum(self.v + accel * dt, 0.0)
        self.x = (self.x + (self.v + v) / 2.0 * dt) % self.length
        self.v = v
        self.resting = np.maximum(self.resting - dt, 0.0)
        for i in np.flatnonzero(self.resting == 0.0):
            change, pushed = self.wants_to_change(i)
            if change:
                self.lane[i] = 1 - self.lane[i]
                self.resting[i] = rest
                self.changes += 1
                self.forced.append(-pushed)
        return accel
