import pathlib
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, World, draw_world, two_walls
from astar import STRAIGHT, astar, euclidean, octile, zero

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
MARGIN = 2.0


def heuristic_experiment():
    world = two_walls()
    inflated = world.inflated(MARGIN)
    cases = [("Dijkstra (h = 0)", zero, 1.0), ("Euclidean", euclidean, 1.0), ("Octile", octile, 1.0),
             ("Octile, w = 1.5", octile, 1.5), ("Octile, w = 3", octile, 3.0), ("Octile, w = 10", octile, 10.0)]
    results, rows = {}, []
    for name, heuristic, weight in cases:
        elapsed = []
        for _ in range(5):
            start = time.perf_counter()
            results[name] = astar(inflated, TWO_WALLS_START, TWO_WALLS_GOAL, 0.5, heuristic, weight)
            elapsed.append(time.perf_counter() - start)
        result = results[name]
        best = results["Dijkstra (h = 0)"].cost
        rows.append(f"| {name} | {len(result.expanded)} | {result.cost:.2f} | {result.cost / best:.3f} | {weight:g} "
                    f"| {1e3 * np.median(elapsed):.0f} |")

    fig, axes = plt.subplots(1, 3, figsize=(14, 3.8))
    for ax, name in zip(axes, ["Dijkstra (h = 0)", "Octile", "Octile, w = 3"]):
        draw_world(ax, world)
        result = results[name]
        ax.scatter(*result.expanded.T, s=3, color="#93C5FD")
        ax.plot(*result.path.T, color=ORANGE, linewidth=2)
        ax.set_title(f"{name}: {len(result.expanded)} expanded, {result.cost:.1f} m")
    fig.tight_layout()
    fig.savefig(RESULTS / "heuristics.png", dpi=150)
    plt.close(fig)
    return ["| 휴리스틱 | 확장한 노드 | 경로 길이 [m] | 최적 대비 비율 | 비율의 상한 w | 시간 [ms] |",
            "| --- | ---: | ---: | ---: | ---: | ---: |", *rows]


def direction_experiment():
    """Measure how much longer grid paths are than the straight line in an empty world."""
    world = World(np.array([0.0, 0.0, 60.0, 60.0]), np.zeros((0, 4)))
    angles = np.deg2rad(np.linspace(0.0, 45.0, 10))
    measured = {"4": [], "8": []}
    for angle in angles:
        goal = np.round(50.0 * np.array([np.cos(angle), np.sin(angle)]))
        for name, moves in [("4", STRAIGHT), ("8", None)]:
            options = {} if moves is None else {"moves": moves}
            result = astar(world, (0.0, 0.0), goal, 1.0, euclidean, **options)
            measured[name].append((np.arctan2(goal[1], goal[0]), result.cost / np.hypot(*goal)))
    fine = np.linspace(0.0, np.pi / 4.0, 100)
    fig, ax = plt.subplots(figsize=(7, 4))
    for name, factor, color in [("4", 1.0, RED), ("8", np.sqrt(2.0) - 1.0, BLUE)]:
        ax.plot(np.rad2deg(fine), np.cos(fine) + factor * np.sin(fine), "--", color=color,
                label=f"{name} directions, predicted")
        points = np.array(measured[name])
        ax.plot(np.rad2deg(points[:, 0]), points[:, 1], "o", color=color, label=f"{name} directions, measured")
    ax.set(xlabel="direction to goal [deg]", ylabel="path length / straight line", title="Empty world")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "directions.png", dpi=150)
    plt.close(fig)


def resolution_experiment():
    """Same direction (22.6 deg) with finer and finer grids."""
    world = World(np.array([0.0, 0.0, 60.0, 60.0]), np.zeros((0, 4)))
    goal = np.array([48.0, 20.0])
    angle = np.arctan2(goal[1], goal[0])
    predicted = np.cos(angle) + (np.sqrt(2.0) - 1.0) * np.sin(angle)
    rows = []
    for resolution in (2.0, 1.0, 0.5, 0.25):
        result = astar(world, (0.0, 0.0), goal, resolution, zero)
        rows.append(f"| {resolution:g} | {predicted:.4f} | {result.cost / np.hypot(*goal):.4f} | {len(result.expanded)} |")
    return ["| 격자 크기 [m] | 예측 길이 비율 | 측정 길이 비율 | Dijkstra가 확장한 노드 |", "| ---: | ---: | ---: | ---: |", *rows]


def animation():
    """Expanded cells in order, at the same pace for the three searches."""
    world = two_walls()
    cases = [("Dijkstra (h = 0)", zero, 1.0), ("Octile", octile, 1.0), ("Octile, w = 3", octile, 3.0)]
    results = [astar(world.inflated(MARGIN), TWO_WALLS_START, TWO_WALLS_GOAL, 0.5, h, w) for _, h, w in cases]
    fig, axes = plt.subplots(1, 3, figsize=(11, 3))
    artists = []
    for ax in axes:
        draw_world(ax, world)
        ax.plot(*TWO_WALLS_START[:2], "o", color=GREEN)
        ax.plot(*TWO_WALLS_GOAL[:2], "o", color=RED)
        artists.append((ax.plot([], [], ".", color="#93C5FD", markersize=2, zorder=0)[0], ax.plot([], [], color=ORANGE, linewidth=2)[0]))
    pace = max(len(result.expanded) for result in results) // 60 + 1

    def draw(k):
        for ax, (name, _, _), result, (cells, line) in zip(axes, cases, results, artists):
            shown = min(k * pace, len(result.expanded))
            cells.set_data(*result.expanded[:shown].T)
            line.set_data(*(result.path.T if shown == len(result.expanded) else ([], [])))
            ax.set_title(f"{name}: {shown}" + (f", {result.cost:.1f} m" if shown == len(result.expanded) else ""), fontsize=10)

    save_gif(fig, draw, range(75), RESULTS / "animation.gif")


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    direction_experiment()
    tables = ["## 휴리스틱과 탐색량 (격자 0.5 m)", "", *heuristic_experiment(), "",
              "## 격자 크기와 경로 길이 (목표 방향 22.6 deg)", "", *resolution_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
