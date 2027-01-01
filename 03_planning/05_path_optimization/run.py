import pathlib
import time
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from adlab.path import Path
from adlab.road import draw_road, obstacle_road
from path_qp import Weights, corridor, solve, solve_all_sides

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED = "#6B7280", "#2563EB", "#EA580C", "#DC2626"
H = 0.5


def smoothing_experiment():
    """Feed sinusoids to the unconstrained problem and compare the gain with the formula."""
    weights, n = Weights(offset=1.0, second=200.0, third=0.0), 1601
    s, free = np.arange(n) * H, np.full(n, 1e3)
    middle = slice(n // 4, n // 4 + 800)
    rows, measured = [], []
    for wavelength in (10.0, 20.0, 25.0, 40.0, 80.0):
        omega = 2.0 * np.pi / wavelength
        d, _ = solve(np.sin(omega * s), -free, free, H, weights, pin_start=False, max_second=1e3)
        gain = np.sqrt(2.0 * np.mean(d[middle] ** 2))
        predicted = 1.0 / (1.0 + weights.second * (2.0 * np.sin(omega * H / 2.0) / H) ** 4)
        measured.append((wavelength, gain))
        rows.append(f"| {wavelength:g} | {predicted:.4f} | {gain:.4f} |")
    wavelength = np.geomspace(8.0, 100.0, 200)
    fig, ax = plt.subplots(figsize=(6.5, 4))
    ax.semilogx(wavelength, 1.0 / (1.0 + weights.second * (2.0 * np.pi / wavelength) ** 4), color=GRAY, label="predicted")
    ax.semilogx(*np.array(measured).T, "o", color=BLUE, label="measured")
    ax.axvline(2.0 * np.pi * weights.second**0.25, color=ORANGE, linestyle="--", label="gain = 1/2")
    ax.set(xlabel="wavelength of the target [m]", ylabel="output / input amplitude", title="Smoothing is a low-pass filter")
    ax.grid(alpha=0.3, which="both")
    ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "smoothing.png", dpi=150)
    plt.close(fig)
    return ["| 파장 [m] | 예측 이득 | 측정 이득 |", "| ---: | ---: | ---: |", *rows]


def side_experiment():
    road = obstacle_road()
    s = np.arange(0.0, 170.0, H)
    names = {-1: "우", 1: "좌"}
    ranked = sorted(solve_all_sides(road, s, H).items(), key=lambda item: np.inf if item[1] is None else item[1][1])
    rows = []
    for sides, result in ranked:
        label = "-".join(names[side] for side in sides)
        if result is None:
            rows.append(f"| {label} | 해 없음 | - | - |")
            continue
        d, cost = result
        path = Path.from_xy(*road.to_xy(s, d))
        rows.append(f"| {label} | {cost:.1f} | {np.abs(d).max():.2f} "
                    f"| {road.car_clearance(path.x, path.y, path.yaw).min():.2f} |")
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.4))
    best_sides, (best, best_cost) = ranked[0]
    axes[0].fill_between(s, *corridor(road, s, best_sides), color="#DBEAFE", step="mid", label="corridor of the best choice")
    for i, (_, result) in enumerate(ranked[1:]):
        if result is not None:
            axes[0].plot(s, result[0], color="#9CA3AF", linewidth=0.8, label="other choices" if i == 0 else None)
    axes[0].plot(s, best, color=BLUE, linewidth=2, label=f"best, cost {best_cost:.1f}")
    axes[0].scatter(road.obstacles[:, 0], road.obstacles[:, 1], color=RED, s=60, label="obstacle")
    axes[0].set(xlabel="s [m]", ylabel="d [m]", title="One QP per left/right choice")
    axes[0].legend(loc="lower right", ncols=2)
    draw_road(axes[1], road)
    axes[1].plot(*road.to_xy(s, best), color=BLUE, label="best path")
    axes[1].legend(loc="upper left", ncols=2)
    fig.tight_layout()
    fig.savefig(RESULTS / "sides.png", dpi=150)
    plt.close(fig)
    return ["| 통과 방향 | 비용 | 최대 횡위치 [m] | 최소 여유 [m] |", "| --- | ---: | ---: | ---: |", *rows]


def scaling_experiment():
    """Longer roads at the same spacing: a smooth target and no active bounds."""
    rows = []
    for length in (100.0, 200.0, 400.0, 800.0, 1600.0):
        s = np.arange(0.0, length, H)
        bound, target, elapsed = np.full(len(s), 4.0), np.sin(2.0 * np.pi * s / 80.0), []
        for _ in range(10):
            start = time.perf_counter()
            solve(target, -bound, bound, H, pin_start=False)
            elapsed.append(time.perf_counter() - start)
        rows.append(f"| {length:g} | {len(s)} | {1e3 * np.median(elapsed):.1f} | {1e6 * np.median(elapsed) / len(s):.1f} |")
    return ["| 도로 길이 [m] | 변수의 수 | 시간 [ms] | 변수당 시간 [μs] |", "| ---: | ---: | ---: | ---: |", *rows]


def animation():
    """Move the middle obstacle sideways: the best side flips, and the path jumps with it."""
    road, s = obstacle_road(), np.arange(0.0, 170.0, H)
    fig, ax = plt.subplots(figsize=(9, 3.6))
    others = [ax.plot([], [], color="#9CA3AF", linewidth=0.8)[0] for _ in range(8)]
    band, = ax.fill([], [], color="#DBEAFE", zorder=0)
    line, = ax.plot([], [], color=BLUE, linewidth=2.5)
    dots = ax.scatter([0, 0, 0], [0, 0, 0], color=RED, s=60, zorder=5)
    ax.set(xlim=(0, 170), ylim=(-5, 5), xlabel="s [m]", ylabel="d [m]")
    sweep = 1.8 * np.cos(np.linspace(0.0, 2.0 * np.pi, 60, endpoint=False))

    def draw(k):
        obstacles = road.obstacles.copy()
        obstacles[1, 1] = sweep[k]
        moved = replace(road, obstacles=obstacles)
        results = {sides: result for sides, result in solve_all_sides(moved, s, H).items() if result is not None}
        best = min(results, key=lambda sides: results[sides][1])
        for other in others:
            other.set_data([], [])
        for other, (d, _) in zip(others, results.values()):
            other.set_data(s, d)
        low, high = corridor(moved, s, best)
        band.set_xy(np.column_stack([np.r_[s, s[::-1]], np.r_[low, high[::-1]]]))
        line.set_data(s, results[best][0])
        dots.set_offsets(obstacles[:, :2])
        ax.set_title("best: " + "-".join("left" if side > 0 else "right" for side in best) + f", cost {results[best][1]:.1f}")

    save_gif(fig, draw, range(60), RESULTS / "animation.gif", fps=8)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 평활화 이득 (횡위치 가중치 1, 2차 미분 가중치 200)", "", *smoothing_experiment(), "",
              "## 좌우 선택 (장애물 3개, 2^3 = 8가지)", "", *side_experiment(), "", "## 변수의 수", "", *scaling_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
