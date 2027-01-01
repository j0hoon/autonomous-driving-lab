import pathlib
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch

from adlab.animation import learning_gif, probe
from sac import train

RESULTS = pathlib.Path(__file__).parent / "results"
SEEDS, UPDATES, GOAL = 5, 6000, 15.0
CARS = [16, 4, 1]
COLORS = {16: "#2563EB", 4: "#EA580C", 1: "#059669"}


def job(task):
    """Same number of gradient updates for every case; fewer cars means each sample is reused more."""
    cars, seed = task
    torch.set_num_threads(1)
    return np.array(train(seed, steps=UPDATES * cars, envs=cars, every=250 * cars)[0])


def snapshots(_=None):
    """Train once more with seed 0 and probe the policy after every evaluation."""
    torch.set_num_threads(1)
    taken, tensor = [], lambda obs: torch.as_tensor(obs, dtype=torch.float32)
    train(0, steps=UPDATES * 16, every=4000, watch=lambda steps, net: taken.append((steps, probe(lambda obs: np.tanh(net(tensor(obs)).detach().numpy()[:, 0])))))
    return taken


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tasks = [(cars, seed) for cars in CARS for seed in range(SEEDS)]
    with ProcessPoolExecutor() as pool:
        taken = pool.submit(snapshots)
        curves = dict(zip(tasks, pool.map(job, tasks)))
        taken = taken.result()
    lines = ["## 표본을 몇 번 다시 쓰는가", "", f"갱신은 모두 {UPDATES}번, 한 번에 표본 256개, 시드 {SEEDS}개. 목표 비용은 {GOAL:g}이다.", "",
             "| 갱신 한 번당 새 표본 | 표본당 재사용 횟수 | 전체 주행 걸음 | 목표까지의 걸음 (중앙값) | 목표에 닿은 시드 | 마지막 5번 평가의 비용 |",
             "| ---: | ---: | ---: | ---: | ---: | ---: |"]
    fig, ax = plt.subplots(figsize=(7, 4))
    for cars in CARS:
        group = np.array([curves[cars, seed] for seed in range(SEEDS)])
        reached = [next((step for step, cost in curve if cost < GOAL), np.inf) for curve in group]
        late = group[:, -5:, 1].mean(axis=1)
        lines.append(f"| {cars} | {256 // cars} | {UPDATES * cars} | {np.median(reached):.0f} | {np.isfinite(reached).sum()}/{SEEDS} "
                     f"| {late.mean():.1f} ± {late.std(ddof=1):.1f} |")
        ax.loglog(group[0, :, 0], np.median(group[:, :, 1], axis=0), color=COLORS[cars], label=f"{cars} new samples per update")
    ax.axhline(12.65, color="#6B7280", linestyle="--", label="LQR")
    ax.set(xlabel="environment steps", ylabel="mean cost over 5 s", title="SAC, median of 5 seeds", ylim=(9, 2000))
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "reuse.png", dpi=150)
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    learning_gif(RESULTS / "animation.gif", "SAC", taken)
