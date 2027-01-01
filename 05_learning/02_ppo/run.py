import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch

for topic in ("04_lqr", "05_mpc"):
    sys.path.insert(0, str(pathlib.Path(__file__).parents[2] / "02_control" / topic))

from adlab.animation import learning_gif, probe
from adlab.path import straight
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, evaluate
from adlab.vehicle import State, VehicleParams
from lqr import LQR
from mpc import MPC
from ppo import train

RESULTS = pathlib.Path(__file__).parent / "results"
SEEDS, SPREADS, GOAL = 5, [1.0, 0.5, 0.2, 0.1], 15.0
CARS = {"있음": VehicleParams(), "없음": VehicleParams(max_steer_rate=1e9)}
LABELS = {"있음": "steering rate limited", "없음": "no rate limit"}
GRAY, BLUE = "#6B7280", "#2563EB"


def lqr_policy(params):
    gain = LQR(params, 10.0, Q_LATERAL, Q_HEADING, R_STEER).gain
    return lambda obs: -(obs * OBS_SCALE) @ gain / params.max_steer


def mpc_policy(params, horizon=60):
    """MPC with the same cost as the reward and with the steering limits as constraints."""
    mpc, path = MPC(params, 10.0, Q_LATERAL, Q_HEADING, R_STEER, horizon), straight()
    steer = lambda x: mpc(State(x=50.0, y=x[0], yaw=x[1], v=10.0, steer=x[2]), path)[1] / params.max_steer
    return lambda obs: np.array([steer(x) for x in obs * OBS_SCALE])


def normalised_costs(policy, params):
    """Cost divided by spread squared, which is constant for a linear controller on a linear car."""
    return [evaluate(policy, params=params, spread=s) / s**2 for s in SPREADS]


def job(task):
    car, seed = task
    torch.set_num_threads(1)
    curve, policy = train(seed, params=CARS[car])
    return curve, normalised_costs(policy, CARS[car])


def mpc_costs(car):
    return normalised_costs(mpc_policy(CARS[car]), CARS[car])


def snapshots(_=None):
    """Train once more with seed 0 and probe the policy after every evaluation."""
    torch.set_num_threads(1)
    taken, tensor = [], lambda obs: torch.as_tensor(obs, dtype=torch.float32)
    train(0, watch=lambda steps, net: taken.append((steps, probe(lambda obs: net(tensor(obs)).detach().numpy()[:, 0]))))
    return taken


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tasks = [(car, seed) for car in CARS for seed in range(SEEDS)]
    with ProcessPoolExecutor() as pool:
        taken = pool.submit(snapshots)
        mpc = pool.map(mpc_costs, CARS)
        outcomes = dict(zip(tasks, pool.map(job, tasks)))
        mpc = dict(zip(CARS, mpc))
        taken = taken.result()
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    lines = ["## LQR, MPC, PPO의 비용", "", f"비용은 초기 오차 배율의 제곱으로 나눴다. PPO는 시드 {SEEDS}개의 평균 ± 표준편차다.", "",
             "| 조향 속도 제한 | 초기 오차 배율 | LQR | MPC | PPO | LQR을 이긴 시드 | MPC를 이긴 시드 |", "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for ax, (car, params) in zip(axes, CARS.items()):
        base = normalised_costs(lqr_policy(params), params)
        costs = np.array([outcomes[car, seed][1] for seed in range(SEEDS)])
        for seed in range(SEEDS):
            ax.semilogy(*np.array(outcomes[car, seed][0]).T, color=BLUE, alpha=0.5, label="PPO (one line per seed)" if seed == 0 else None)
        ax.axhline(base[0], color=GRAY, linestyle="--", label="LQR")
        ax.axhline(mpc[car][0], color="#EA580C", linestyle=":", label="MPC")
        ax.set(xlabel="environment steps", title=LABELS[car], ylim=(9, 200))
        ax.grid(alpha=0.3)
        ax.legend()
        lines += [f"| {car} | {s:g} | {b:.2f} | {m:.2f} | {c.mean():.2f} ± {c.std(ddof=1):.2f} | {np.sum(c < b)}/{SEEDS} | {np.sum(c < m)}/{SEEDS} |"
                  for s, b, m, c in zip(SPREADS, base, mpc[car], costs.T)]
    reached = [next((step for step, cost in outcomes["있음", seed][0] if cost < GOAL), np.inf) for seed in range(SEEDS)]
    lines += ["", f"조향 속도 제한이 있을 때 비용 {GOAL:g}까지의 걸음 (중앙값): {np.median(reached):.0f}"]
    axes[0].set_ylabel("mean cost over 5 s")
    fig.tight_layout()
    fig.savefig(RESULTS / "learning.png", dpi=150)
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    learning_gif(RESULTS / "animation.gif", "PPO", taken)
