import copy

import numpy as np
import torch
from torch import nn

from adlab.tracking_env import TrackingEnv, evaluate

GAMMA, REWARD_SCALE = 0.99, 0.1


def network(inputs, outputs, width=64):
    return nn.Sequential(nn.Linear(inputs, width), nn.ReLU(), nn.Linear(width, width), nn.ReLU(), nn.Linear(width, outputs))


def sample(actor, obs):
    """Draw tanh-squashed Gaussian actions with their log probability."""
    mean, log_std = actor(obs).chunk(2, dim=1)
    dist = torch.distributions.Normal(mean, log_std.clamp(-5.0, 1.0).exp())
    raw = dist.rsample()
    squash = 2.0 * (np.log(2.0) - raw - nn.functional.softplus(-2.0 * raw))
    return torch.tanh(raw), dist.log_prob(raw) - squash


def train(seed, steps=200_000, envs=16, batch=256, target_entropy=-1.0, every=10_000, gamma=GAMMA, watch=lambda steps, net: None):
    """Return the learning curve as (environment steps, cost) pairs and the mean policy."""
    torch.manual_seed(seed)
    rng, env = np.random.default_rng(seed), TrackingEnv(envs, seed)
    actor, critics = network(3, 2), [network(4, 1), network(4, 1)]
    targets, log_alpha = copy.deepcopy(critics), nn.Parameter(torch.tensor(-2.0))
    weights = [p for net in critics for p in net.parameters()]
    target_weights = [p for net in targets for p in net.parameters()]
    actor_optimizer = torch.optim.Adam(actor.parameters(), lr=1e-3)
    critic_optimizer = torch.optim.Adam(weights, lr=1e-3)
    alpha_optimizer = torch.optim.Adam([log_alpha], lr=1e-3)
    lowest = lambda nets, obs, action: torch.min(*(net(torch.cat([obs, action], dim=1)) for net in nets))
    tensor = lambda values: torch.as_tensor(values, dtype=torch.float32)
    policy = lambda obs: np.tanh(actor(tensor(obs)).detach().numpy()[:, 0])
    memory, obs, curve = np.zeros((steps, 8), dtype=np.float32), env.reset(), []
    watch(0, actor)
    for k in range(steps // envs):
        action = sample(actor, tensor(obs))[0].detach().numpy()[:, 0]
        following, reward, reached, _ = env.step(action)
        memory[k * envs:(k + 1) * envs] = np.column_stack([obs, action, REWARD_SCALE * reward, reached])
        obs = following
        if k * envs >= 2000:
            rows = tensor(memory[rng.integers((k + 1) * envs, size=batch)])
            now, used, gain, later = rows[:, :3], rows[:, 3:4], rows[:, 4:5], rows[:, 5:]
            alpha = log_alpha.exp().detach()
            with torch.no_grad():
                next_action, next_log_prob = sample(actor, later)
                goal = gain + gamma * (lowest(targets, later, next_action) - alpha * next_log_prob)
            loss = sum((net(torch.cat([now, used], dim=1)) - goal).pow(2).mean() for net in critics)
            critic_optimizer.zero_grad()
            loss.backward()
            critic_optimizer.step()
            new_action, log_prob = sample(actor, now)
            actor_optimizer.zero_grad()
            (alpha * log_prob - lowest(critics, now, new_action)).mean().backward()
            actor_optimizer.step()
            alpha_optimizer.zero_grad()
            (-log_alpha * (log_prob.detach() + target_entropy).mean()).backward()
            alpha_optimizer.step()
            with torch.no_grad():
                for a, b in zip(target_weights, weights):
                    a.lerp_(b, 0.005)
        if (k + 1) % (every // envs) == 0:
            curve.append(((k + 1) * envs, evaluate(policy)))
            watch((k + 1) * envs, actor)
    return curve, policy
