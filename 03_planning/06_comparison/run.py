import pathlib
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
for topic in ("03_planning/01_astar", "03_planning/02_hybrid_astar", "03_planning/03_rrt_star",
              "03_planning/04_frenet_lattice", "03_planning/05_path_optimization",
              "02_control/02_pure_pursuit", "02_control/04_lqr"):
    sys.path.insert(0, str(ROOT / topic))

from adlab.animation import Car, save_gif
from adlab.path import Path
from adlab.road import draw_road, obstacle_road
from adlab.simulation import metrics, simulate
from adlab.vehicle import State, VehicleParams
from adlab.world import TWO_WALLS_GOAL, TWO_WALLS_START, draw_world, two_walls
from astar import astar
from hybrid_astar import hybrid_astar
from lattice import LatticePlanner, drive
from lqr import LQR
from path_qp import solve_all_sides
from pure_pursuit import PurePursuit
from rrt_star import rrt

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
COLORS = {"A*": "#DC2626", "RRT*": "#EA580C", "Hybrid A*": "#2563EB", "Lattice": "#EA580C", "QP": "#2563EB"}
MARGIN = 2.0
HEADER = ["| 플래너 | 제어기 | 계획 시간 [ms] | 길이 [m] | 계획 최대 곡률 [1/m] | 최대 횡오차 [m] | 주행 중 최소 여유 [m] |",
          "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]


def timed(function):
    start = time.perf_counter()
    result = function()
    return result, 1e3 * (time.perf_counter() - start)


def track(name, points, elapsed, controllers, speed, clearance, end_margin):
    """Track one planned path with every controller. Return table rows and the first log."""
    path = Path.from_xy(*points)
    smooth = np.convolve(path.curvature, np.ones(5) / 5.0, mode="valid")
    rows, logs = [], []
    for label, controller in controllers.items():
        start = State(x=path.x[0], y=path.y[0], yaw=path.yaw[0], v=speed)
        log = simulate(controller, path, start, PARAMS, end_margin=end_margin)
        rows.append(f"| {name} | {label} | {elapsed:.0f} | {path.s[-1]:.1f} | {np.abs(smooth).max():.3f} "
                    f"| {metrics(log)['lateral_max_m']:.3f} | {clearance(log.x, log.y, log.yaw).min():.2f} |")
        logs.append(log)
    return rows, logs[0]


def open_space():
    world, speed = two_walls(), 3.0
    inflated = world.inflated(MARGIN)
    plans = {
        "A*": timed(lambda: astar(inflated, TWO_WALLS_START, TWO_WALLS_GOAL, 0.5).path.T),
        "RRT*": timed(lambda: rrt(inflated, TWO_WALLS_START, TWO_WALLS_GOAL, 3000).path.T),
        "Hybrid A*": timed(lambda: hybrid_astar(world, TWO_WALLS_START, TWO_WALLS_GOAL, allow_reverse=False).poses[:, :2].T),
    }
    controllers = {"Pure Pursuit": PurePursuit(PARAMS.wheelbase, 3.0), "LQR": LQR(PARAMS, speed, r=10.0)}
    fig, ax = plt.subplots(figsize=(9, 6))
    draw_world(ax, world)
    rows, logs = [], []
    for name, (points, elapsed) in plans.items():
        lines, log = track(name, points, elapsed, controllers, speed, world.car_clearance, 3.0)
        rows += lines
        logs.append(log)
        ax.plot(*points, "--", color=COLORS[name], linewidth=1)
        ax.plot(log.x, log.y, color=COLORS[name], label=name)
    ax.set_title("Open space at 3 m/s (dashed: planned, solid: driven by Pure Pursuit)")
    ax.legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(RESULTS / "open_space.png", dpi=150)
    plt.close(fig)
    animation(world, plans, logs)
    return [*HEADER, *rows]


def structured_road():
    road, speed = obstacle_road(), 10.0
    s = np.arange(0.0, 180.0, 0.5)

    def lattice():
        log = drive(LatticePlanner(road, np.linspace(-road.half_width, road.half_width, 33)), 180.0)
        return road.to_xy(log[:, 1], log[:, 2])

    def qp():
        solutions = [result for result in solve_all_sides(road, s, 0.5).values() if result is not None]
        return road.to_xy(s, min(solutions, key=lambda item: item[1])[0])

    plans = {"Lattice": timed(lattice), "QP": timed(qp)}
    controllers = {"Pure Pursuit": PurePursuit(PARAMS.wheelbase, 6.0), "LQR": LQR(PARAMS, speed, r=10.0)}
    fig, ax = plt.subplots(figsize=(12, 3.6))
    draw_road(ax, road)
    rows = []
    for name, (points, elapsed) in plans.items():
        lines, log = track(name, points, elapsed, controllers, speed, road.car_clearance, 10.0)
        rows += lines
        ax.plot(log.x, log.y, color=COLORS[name], label=name)
    ax.set_title("Road at 10 m/s (driven by Pure Pursuit)")
    ax.legend(loc="upper left", ncols=3)
    fig.tight_layout()
    fig.savefig(RESULTS / "road.png", dpi=150)
    plt.close(fig)
    return [*HEADER, *rows]


def animation(world, plans, logs):
    """Each plan and the car that follows it with Pure Pursuit."""
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.2))
    artists = []
    for ax, (name, (points, _)) in zip(axes, plans.items()):
        draw_world(ax, world)
        ax.plot(*points, "--", color="#6B7280", linewidth=1.2)
        ax.set_title(name)
        artists.append((ax.plot([], [], color=COLORS[name], linewidth=2)[0], Car(ax, COLORS[name])))

    def draw(k):
        for (trail, car), log in zip(artists, logs):
            i = min(k, len(log.t) - 1)
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            car.set(log.x[i], log.y[i], log.yaw[i], log.steer[i])

    save_gif(fig, draw, range(0, max(len(log.t) for log in logs) + 50, 6), RESULTS / "animation.gif")


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 열린 공간 (두 벽, 3 m/s)", "", *open_space(), "", "## 도로 (장애물 3개, 10 m/s)", "", *structured_road(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
