import copy

import numpy as np
import torch
from torch import nn

from adlab.tracking_env import TrackingEnv, evaluate

GAMMA, REWARD_SCALE = 0.99, 0.1


def network(inputs, outputs, width=64):
    return nn.Sequential(nn.Linear(inputs, width), nn.ReLU(), nn.Linear(width, width), nn.ReLU(), nn.Linear(width, outputs))


def action_set(levels):
    """Steering commands in [-1, 1], denser around straight ahead."""
    return np.linspace(-1.0, 1.0, levels) ** 3


def train(seed, steps=200_000, levels=9, envs=16, batch=256, every=10_000, gamma=GAMMA, watch=lambda steps, net: None):
    """Return the learning curve as (environment steps, cost) pairs, the greedy policy and the action values."""
    torch.manual_seed(seed)
    rng, env = np.random.default_rng(seed), TrackingEnv(envs, seed)
    actions = action_set(levels)
    q = network(3, levels)
    target = copy.deepcopy(q)
    optimizer = torch.optim.Adam(q.parameters(), lr=1e-3)
    values = lambda obs: q(torch.as_tensor(obs, dtype=torch.float32)).detach().numpy()
    greedy = lambda obs: values(obs).argmax(1)
    policy = lambda obs: actions[greedy(obs)]
    memory, obs, curve = np.zeros((steps, 8), dtype=np.float32), env.reset(), []
    watch(0, q)
    for k in range(steps // envs):
        epsilon = max(0.05, 1.0 - k * envs / (0.2 * steps))
        chosen = np.where(rng.random(envs) < epsilon, rng.integers(levels, size=envs), greedy(obs))
        following, reward, reached, _ = env.step(actions[chosen])
        memory[k * envs:(k + 1) * envs] = np.column_stack([obs, chosen, REWARD_SCALE * reward, reached])
        obs = following
        if k * envs >= 2000:
            rows = torch.as_tensor(memory[rng.integers((k + 1) * envs, size=batch)])
            with torch.no_grad():
                best = q(rows[:, 5:]).argmax(1, keepdim=True)
                goal = rows[:, 4:5] + gamma * target(rows[:, 5:]).gather(1, best)
            loss = nn.functional.smooth_l1_loss(q(rows[:, :3]).gather(1, rows[:, 3:4].long()), goal)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            with torch.no_grad():
                for a, b in zip(target.parameters(), q.parameters()):
                    a.lerp_(b, 0.005)
        if (k + 1) % (every // envs) == 0:
            curve.append(((k + 1) * envs, evaluate(policy)))
            watch((k + 1) * envs, q)
    return curve, policy, values
