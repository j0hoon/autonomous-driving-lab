import pathlib
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch
from scipy.linalg import solve_discrete_are

from adlab.animation import learning_gif, probe
from adlab.lateral_model import discrete_error_model
from adlab.simulation import CONTROL_DT
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, TrackingEnv, evaluate
from adlab.vehicle import VehicleParams
from dqn import GAMMA, REWARD_SCALE, action_set, train

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS, SEEDS = VehicleParams(), 5
CASES = [(5, 0.99), (9, 0.99), (17, 0.99), (9, 0.95)]
GRAY, BLUE, ORANGE = "#6B7280", "#2563EB", "#EA580C"


def riccati(gamma=1.0):
    a, b, _ = discrete_error_model(10.0, PARAMS, CONTROL_DT)
    q, r = np.diag([Q_LATERAL, Q_HEADING, 0.0]), np.array([[R_STEER]])
    p = solve_discrete_are(np.sqrt(gamma) * a, np.sqrt(gamma) * b, q, r)
    return p, np.linalg.solve(r + gamma * b.T @ p @ b, gamma * b.T @ p @ a)[0]


def action_costs(obs, levels, gamma=1.0):
    """Cost of trying each action once and steering like LQR afterwards, one column per action."""
    p, _ = riccati(gamma)
    x, env, columns = obs * OBS_SCALE, TrackingEnv(1, 0), []
    for action in action_set(levels):
        steer_cmd = action * PARAMS.max_steer
        after = env.dynamics(x, np.full(len(x), steer_cmd))
        now = Q_LATERAL * x[:, 0] ** 2 + Q_HEADING * x[:, 1] ** 2 + R_STEER * steer_cmd**2
        columns.append(now + gamma * np.einsum("ij,jk,ik->i", after, p, after))
    return np.stack(columns, axis=1)


def job(task):
    """Learning curve, and the error of the learned differences between the two best actions."""
    (levels, gamma), seed = task
    torch.set_num_threads(1)
    curve, _, values = train(seed, levels=levels, gamma=gamma)
    obs = TrackingEnv(2000, 0).x / OBS_SCALE
    costs, rows = action_costs(obs, levels, gamma), np.arange(len(obs))
    first, second = np.argsort(costs, axis=1)[:, :2].T
    learned = -values(obs) / REWARD_SCALE
    gap = costs[rows, second] - costs[rows, first]
    error = learned[rows, second] - learned[rows, first] - gap
    return curve, np.median(gap), np.median(np.abs(error)), costs.min(axis=1).std()


def snapshots(_=None):
    """Train once more with seed 0 and probe the policy after every evaluation."""
    torch.set_num_threads(1)
    taken, tensor = [], lambda obs: torch.as_tensor(obs, dtype=torch.float32)
    train(0, watch=lambda steps, net: taken.append((steps, probe(lambda obs: action_set(9)[net(tensor(obs)).detach().numpy().argmax(1)]))))
    return taken


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tasks = [(case, seed) for case in CASES for seed in range(SEEDS)]
    with ProcessPoolExecutor() as pool:
        taken = pool.submit(snapshots)
        outcomes = list(pool.map(job, tasks))
        taken = taken.result()
    gain = riccati()[1]
    lqr = evaluate(lambda obs: -(obs * OBS_SCALE) @ gain / PARAMS.max_steer)
    floors = {n: evaluate(lambda obs: action_set(n)[action_costs(obs, n).argmin(1)]) for n in (3, 5, 9, 17, 33)}
    lines = ["## 행동의 개수만으로 정해지는 비용", "", f"LQR(연속 행동)의 비용은 {lqr:.2f}다.", "",
             "| 행동의 수 | 가치를 정확히 알 때의 비용 |", "| ---: | ---: |", *(f"| {n} | {c:.2f} |" for n, c in floors.items()), "",
             "## DQN", "", f"시드 {SEEDS}개. 비용은 마지막 5만 걸음 동안 5번 평가한 값이다.", "",
             "| 행동의 수 | 할인율 | 비용 평균 | 비용 최대 | 두 행동의 가치 차이 (중앙값) | 학습한 차이의 오차 (중앙값) | 가치의 표준편차 |",
             "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for i, (levels, gamma) in enumerate(CASES):
        group = outcomes[i * SEEDS:(i + 1) * SEEDS]
        curves = np.array([g[0] for g in group])
        late, (gap, error, spread) = curves[:, -5:, 1], np.mean([g[1:] for g in group], axis=0)
        lines.append(f"| {levels} | {gamma} | {late.mean():.1f} | {late.max():.1f} | {gap:.3f} | {error:.3f} | {spread:.1f} |")
        if levels == 9:
            ax = axes[int(gamma < GAMMA)]
            ax.semilogy(curves[0, :, 0], curves[:, :, 1].T, color=BLUE, alpha=0.5)
            ax.axhline(floors[9], color=ORANGE, linestyle="--", label="9 actions, exact values")
            ax.axhline(lqr, color=GRAY, linestyle="--", label="LQR")
            ax.set(xlabel="environment steps", title=f"discount {gamma}, one line per seed", ylim=(9, 200))
            ax.grid(alpha=0.3)
            ax.legend()
    axes[0].set_ylabel("mean cost over 5 s")
    fig.tight_layout()
    fig.savefig(RESULTS / "learning.png", dpi=150)
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    learning_gif(RESULTS / "animation.gif", "DQN", taken)
