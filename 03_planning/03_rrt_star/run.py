import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, World, draw_world, two_walls
from rrt_star import rrt, shortest_path

RESULTS = pathlib.Path(__file__).parent / "results"
BLUE, ORANGE, RED = "#2563EB", "#EA580C", "#DC2626"
SAMPLES, SEEDS = 3000, 15
CHECKPOINTS = (500, 1000, 2000, 3000)
MARGIN = 2.0


def convergence_experiment():
    world = two_walls()
    inflated = world.inflated(MARGIN)
    optimum = shortest_path(inflated, TWO_WALLS_START, TWO_WALLS_GOAL)
    results = {name: [rrt(inflated, TWO_WALLS_START, TWO_WALLS_GOAL, SAMPLES, seed, star) for seed in range(SEEDS)]
               for name, star in (("RRT", False), ("RRT*", True))}
    rows = []
    for name, runs in results.items():
        history = np.array([run.history for run in runs]) / optimum
        cells = []
        for k in CHECKPOINTS:
            values = history[:, k - 1]
            solved = np.isfinite(values).sum()
            cells.append(f"{np.median(values):.3f} ({solved}/{SEEDS})")
        rows.append(f"| {name} | " + " | ".join(cells) + " |")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for ax, (name, runs) in zip(axes, results.items()):
        run = runs[0]
        draw_world(ax, world)
        for child, parent in enumerate(run.parents):
            if parent >= 0:
                ax.plot(*run.nodes[[child, parent]].T, color="#93C5FD", linewidth=0.5)
        ax.plot(*run.path.T, color=ORANGE, linewidth=2)
        ax.set_title(f"{name}, seed 0: {run.cost:.1f} m (optimum {optimum:.1f} m)")
    for (name, runs), color in zip(results.items(), (RED, BLUE)):
        history = np.array([run.history for run in runs]) / optimum
        axes[2].plot(np.arange(1, SAMPLES + 1), np.median(history, axis=0), color=color, label=name)
    axes[2].axhline(1.0, color="#6B7280", linestyle="--", label="optimum")
    axes[2].set(xlabel="samples", ylabel="path length / optimum", title=f"Median of {SEEDS} seeds")
    axes[2].grid(alpha=0.3)
    axes[2].legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "convergence.png", dpi=150)
    plt.close(fig)
    header = " | ".join(f"표본 {k}개" for k in CHECKPOINTS)
    return [f"최단 경로 길이 {optimum:.2f} m. 값은 최단 대비 비율의 중앙값이고, 괄호는 해를 찾은 시드의 수다.", "",
            f"| 방법 | {header} |", "| --- |" + " ---: |" * len(CHECKPOINTS), *rows]


def passage_experiment():
    """One wall with a gap of varying width; count the samples until the first solution."""
    widths, seeds, limit = np.array([0.5, 1.0, 2.0, 4.0, 8.0]), 40, 20000
    medians, rows = [], []
    for width in widths:
        world = World(np.array([0.0, 0.0, 60.0, 40.0]),
                      np.array([[28.0, 0.0, 32.0, 20.0 - width / 2.0], [28.0, 20.0 + width / 2.0, 32.0, 40.0]]))
        counts = [len(rrt(world, (5.0, 5.0), (55.0, 35.0), limit, seed, star=False, stop_at_first=True).history)
                  for seed in range(seeds)]
        medians.append(np.median(counts))
        rows.append(f"| {width:g} | {np.median(counts):.0f} | {np.percentile(counts, 90):.0f} |")
    slope = np.polyfit(np.log(widths), np.log(medians), 1)[0]
    fig, ax = plt.subplots(figsize=(6.5, 4))
    ax.loglog(widths, medians, "o-", color=BLUE, label=f"median of {seeds} seeds (slope {slope:.2f})")
    ax.loglog(widths, medians[0] * widths[0] / widths, "--", color=ORANGE, label="slope -1")
    ax.set(xlabel="gap width [m]", ylabel="samples until first path", title="Narrow passage")
    ax.grid(alpha=0.3, which="both")
    ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "passage.png", dpi=150)
    plt.close(fig)
    return ["| 통로 폭 [m] | 첫 해까지의 표본 수 (중앙값) | 90 백분위 |", "| ---: | ---: | ---: |", *rows, "",
            f"로그-로그 기울기 {slope:.2f}"]


def animation():
    """The same random samples grow both trees; only RRT* rewires them."""
    from matplotlib.collections import LineCollection

    world = two_walls()
    inflated, counts = world.inflated(MARGIN), np.unique(np.geomspace(20, 2000, 36).round().astype(int))
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.7))
    artists = []
    for ax in axes:
        draw_world(ax, world)
        ax.plot(*TWO_WALLS_GOAL[:2], "o", color=RED)
        artists.append((ax.add_collection(LineCollection([], colors="#93C5FD", linewidths=0.6)),
                        ax.plot([], [], color=ORANGE, linewidth=2)[0]))

    def draw(k):
        count = int(counts[min(k, len(counts) - 1)])
        for ax, name, (tree, line) in zip(axes, ("RRT", "RRT*"), artists):
            run = rrt(inflated, TWO_WALLS_START, TWO_WALLS_GOAL, count, 0, name == "RRT*")
            tree.set_segments(np.stack([run.nodes[1:], run.nodes[run.parents[1:]]], axis=1))
            line.set_data(*(([], []) if run.path is None else run.path.T))
            ax.set_title(f"{name}, {count} samples: " + ("no path yet" if run.path is None else f"{run.cost:.1f} m"), fontsize=10)

    save_gif(fig, draw, range(len(counts) + 6), RESULTS / "animation.gif", fps=5)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 수렴", "", *convergence_experiment(), "", "## 좁은 통로", "", *passage_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
