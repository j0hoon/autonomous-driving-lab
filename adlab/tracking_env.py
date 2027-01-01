import numpy as np

from adlab.simulation import CONTROL_DT, PHYSICS_DT
from adlab.vehicle import VehicleParams

Q_LATERAL, Q_HEADING, R_STEER = 1.0, 1.0, 10.0
OBS_SCALE = np.array([1.0, 0.2, 0.2])


class TrackingEnv:
    """Batch of cars on a straight road whose reward is the negative LQR cost; LQR is optimal only while no limit binds."""

    def __init__(self, count: int, seed: int, speed=10.0, horizon=100, params=VehicleParams(), spread=1.0):
        self.count, self.speed, self.horizon, self.params = count, speed, horizon, params
        self.spread = spread
        self.rng = np.random.default_rng(seed)
        self.reset()

    def sample(self, count):
        return self.spread * self.rng.uniform([-1.5, -0.2, -0.1], [1.5, 0.2, 0.1], (count, 3))

    def reset(self):
        self.x = self.sample(self.count)
        self.age = np.arange(self.count) * self.horizon // self.count
        return self.x / OBS_SCALE

    def dynamics(self, x, steer_cmd):
        p = self.params
        e, heading, steer = x.T
        for _ in range(round(CONTROL_DT / PHYSICS_DT)):
            rate = np.clip((steer_cmd - steer) / p.steer_lag, -p.max_steer_rate, p.max_steer_rate)
            e = e + self.speed * np.sin(heading) * PHYSICS_DT
            heading = heading + self.speed / p.wheelbase * np.tan(steer) * PHYSICS_DT
            steer = steer + rate * PHYSICS_DT
        return np.stack([e, heading, steer], axis=1)

    def step(self, action):
        """Actions in [-1, 1] scale the steering limit; time limits are not terminal states."""
        steer_cmd = np.clip(action, -1.0, 1.0) * self.params.max_steer
        reward = -(Q_LATERAL * self.x[:, 0] ** 2 + Q_HEADING * self.x[:, 1] ** 2 + R_STEER * steer_cmd**2)
        following = self.dynamics(self.x, steer_cmd)
        self.age += 1
        over = (self.age >= self.horizon) | (np.abs(following[:, 0]) > 5.0) | (np.abs(following[:, 1]) > 1.2)
        self.x = np.where(over[:, None], self.sample(self.count), following)
        self.age[over] = 0
        return self.x / OBS_SCALE, reward, following / OBS_SCALE, over


def evaluate(policy, count=200, seed=12345, params=VehicleParams(), spread=1.0):
    """Mean cost over 5 s from fixed initial states; policy maps observations to actions in [-1, 1]."""
    env = TrackingEnv(count, seed, params=params, spread=spread)
    x, cost = env.x, np.zeros(count)
    for _ in range(env.horizon):
        steer_cmd = np.clip(policy(x / OBS_SCALE), -1.0, 1.0) * env.params.max_steer
        cost += Q_LATERAL * x[:, 0] ** 2 + Q_HEADING * x[:, 1] ** 2 + R_STEER * steer_cmd**2
        x = env.dynamics(x, steer_cmd)
    return float(cost.mean())
