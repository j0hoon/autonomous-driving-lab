import torch
from torch import nn

from adlab.tracking_env import TrackingEnv, evaluate
from adlab.vehicle import VehicleParams

GAMMA, LAMBDA, REWARD_SCALE = 0.99, 0.95, 0.1


def network(inputs, outputs, width=64):
    return nn.Sequential(nn.Linear(inputs, width), nn.Tanh(), nn.Linear(width, width), nn.Tanh(), nn.Linear(width, outputs))


def train(seed, steps=200_000, envs=32, length=64, epochs=10, batch=256, clip=0.2, every=10_000, params=VehicleParams(),
          watch=lambda steps, net: None):
    """Return the learning curve as (environment steps, cost) pairs and the mean policy."""
    torch.manual_seed(seed)
    env = TrackingEnv(envs, seed, params=params)
    actor, critic = network(3, 1), network(3, 1)
    with torch.no_grad():
        actor[-1].weight.mul_(0.01)
    log_std = nn.Parameter(torch.tensor([-1.0]))
    parameters = [*actor.parameters(), *critic.parameters(), log_std]
    optimizer = torch.optim.Adam(parameters, lr=3e-4)
    tensor = lambda values: torch.as_tensor(values, dtype=torch.float32)
    policy = lambda obs: actor(tensor(obs)).detach().numpy()[:, 0]
    obs, curve, updates = tensor(env.reset()), [], steps // (envs * length)
    watch(0, actor)
    for update in range(updates):
        optimizer.param_groups[0]["lr"] = 3e-4 * (1.0 - update / updates)
        rows = []
        with torch.no_grad():
            for _ in range(length):
                dist = torch.distributions.Normal(actor(obs), log_std.exp())
                action = dist.sample()
                following, reward, reached, over = env.step(action.numpy()[:, 0])
                value = critic(obs)[:, 0]
                delta = REWARD_SCALE * tensor(reward) + GAMMA * critic(tensor(reached))[:, 0] - value
                rows.append((obs, action, dist.log_prob(action), value, delta, tensor(~over)))
                obs = tensor(following)
        states, actions, log_probs, values, deltas, goes_on = (torch.stack(column) for column in zip(*rows))
        advantages, running = torch.zeros_like(deltas), torch.zeros(envs)
        for t in reversed(range(length)):
            running = deltas[t] + GAMMA * LAMBDA * goes_on[t] * running
            advantages[t] = running
        returns = (advantages + values).reshape(-1, 1)
        states, actions, log_probs = states.reshape(-1, 3), actions.reshape(-1, 1), log_probs.reshape(-1, 1)
        advantages = ((advantages - advantages.mean()) / advantages.std()).reshape(-1, 1)
        for _ in range(epochs):
            for pick in torch.randperm(len(states)).split(batch):
                dist = torch.distributions.Normal(actor(states[pick]), log_std.exp())
                ratio = (dist.log_prob(actions[pick]) - log_probs[pick]).exp()
                gain = torch.min(ratio * advantages[pick], ratio.clamp(1.0 - clip, 1.0 + clip) * advantages[pick])
                loss = -gain.mean() + 0.5 * (critic(states[pick]) - returns[pick]).pow(2).mean()
                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(parameters, 0.5)
                optimizer.step()
        done = (update + 1) * envs * length
        if done // every > (done - envs * length) // every or update == updates - 1:
            curve.append((done, evaluate(policy, params=params)))
            watch(done, actor)
    return curve, policy
